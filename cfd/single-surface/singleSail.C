// SPDX-License-Identifier: GPL-3.0-or-later
// bird3 single-surface reduced membrane. OpenCFD OpenFOAM v2412, double/Int32.
// Original implementation; the OpenFOAM headers and runtime are separate dependencies.
#include "points0MotionSolver.H"
#include "addToRunTimeSelectionTable.H"
#include "fvMesh.H"
#include "volFields.H"
#include "PstreamReduceOps.H"
#include "OSspecific.H"
#include "Time.H"
#include <array>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <vector>

namespace Foam
{
namespace bird3
{
constexpr double pi = 3.14159265358979323846;
constexpr int nMode = 4;
using Q = std::array<double,nMode>;
using Mat = std::array<Q,nMode>;

struct V
{
    double x, y;
    V operator+(V v) const {return {x+v.x, y+v.y};}
    V operator-(V v) const {return {x-v.x, y-v.y};}
    V operator*(double a) const {return {a*x, a*y};}
    V rot(double a) const
    {
        const double c = std::cos(a), s = std::sin(a);
        return {x*c-y*s, x*s+y*c};
    }
    V perp() const {return {-y, x};}
    double dot(V v) const {return x*v.x+y*v.y;}
    double length() const {return std::hypot(x,y);}
};

inline double unit(double x) {return std::min(1.,std::max(0.,x));}
inline double fade(double x)
{
    const double r = unit(x);
    return 1.-r*r*(3.-2.*r);
}
inline double sq(double x) {return x*x;}

struct Rigid
{
    double h, hdd, pitch, rate, acc;
};

struct Basis
{
    V p, arm;
    double a,b,c;

    V position(const Q& q, double R) const
    {
        return p + (arm.rot(q[3]/R)-arm) + V{0.,a*q[0]+b*q[1]+c*q[2]};
    }

    std::array<V,4> derivatives(const Q& q, double R) const
    {
        return {{V{0.,a},V{0.,b},V{0.,c},arm.rot(q[3]/R).perp()*(1./R)}};
    }
};

struct Params
{
    double f, r, z, gain, limit, spar, R, rod, L, rise, join, bay, position;
    double depth, rho, nu, h, eh, gh, mu, Tc, Ts, line;
    bool tip;
    scalarList coeff;

    explicit Params(const dictionary& d)
    :
        f(d.get<scalar>("frequency")),r(d.get<scalar>("hingeRadius")),
        z(d.get<scalar>("hingeOffset")),gain(d.get<scalar>("gain")),
        limit(d.get<scalar>("twistLimit")),spar(d.get<scalar>("spar")),
        R(d.get<scalar>("sleeve")),rod(d.get<scalar>("diagonalX")),
        L(d.get<scalar>("clothRun")),rise(d.get<scalar>("clothRise")),
        join(d.get<scalar>("clothJoin")),bay(d.get<scalar>("bay")),
        position(d.get<scalar>("positionInBay")),depth(d.get<scalar>("depth")),
        rho(d.get<scalar>("airDensity")),nu(d.get<scalar>("nu")),
        h(d.get<scalar>("thickness")),eh(d.get<scalar>("modulus")*h),
        gh(d.get<scalar>("shear")*h),mu(d.get<scalar>("arealMass")),
        Tc(d.get<scalar>("chordTension")),Ts(d.get<scalar>("spanTension")),
        line(d.get<scalar>("lineTension")),tip(d.get<bool>("tipBay")),
        coeff(d.lookup("flapCoefficients"))
    {
        if (coeff.size()!=13 || !(R>spar && L>join && bay>0 && mu>0 && depth>0
            && position>0 && position<1 && eh>0 && gh>0 && Tc>0 && Ts>0 && line>0))
        {
            FatalErrorInFunction << "Invalid singleSailCoeffs" << exit(FatalError);
        }
    }

    double zbase(double x) const
    {
        const double s = unit(x/L);
        return spar + 4.*rise*s*(1.-s);
    }

    Rigid driver(double t) const
    {
        double beta=coeff[0], v=0., a=0., j=0.;
        for (int k=1; k<=6; ++k)
        {
            const double w=2.*pi*k*f, cs=std::cos(w*t), sn=std::sin(w*t);
            const double d=coeff[2*k-1]*cs+coeff[2*k]*sn;
            const double q=w*(coeff[2*k]*cs-coeff[2*k-1]*sn);
            beta+=d;
            v+=q;
            a-=w*w*d;
            j-=w*w*q;
        }
        const double h0=r*std::sin(beta)+z*std::cos(beta);
        const double hdd=(r*std::cos(beta)-z*std::sin(beta))*a-h0*v*v;
        const double theta=std::min(limit,std::max(-limit,gain*v));
        const bool clipped=std::abs(gain*v)>=limit;
        return {h0,hdd,theta,clipped?0.:gain*a,clipped?0.:gain*j};
    }

    // Analytical mesh extension. The two wall traces use the same deformation.
    // At the exposed tube we use exact concentric rotation, and at the hem
    // the common transverse DOF. The inner diagonal remains attached to frame.
    Basis modes(V p) const
    {
        const double s=unit((p.x-join)/(L-join));
        const double t=4.*s*(1.-s);
        const double dWall=std::hypot(std::max(0.,std::max(-p.x,p.x-L)),
                                      std::max(0.,std::abs(p.y-zbase(p.x)-h/2)-h/2));
        const double dTube=std::max(0.,p.length()-R);
        double tissue=(p.x>join && dTube>1.e-10)
            ? sq(dTube)/(sq(dTube)+sq(dWall)*std::exp(-sq(dTube/(3.*R)))) : 0.;
        if (dWall<1.e-10 && p.x>join+1.e-10) tissue=1.;
        const double dRod=rod>0.
            ? std::max(0.,std::hypot((p.x-rod)/1.102938335,p.y)-0.001) : L;
        const double away=rod>0. ? sq(dRod)/(sq(dRod)+sq(dWall)+1.e-30) : 1.;
        const double rigidCut=(rod>0. && dRod<1.e-10) ? 0. : 1.;
        const double up=rigidCut*away*tissue*fade(dWall/(0.42*L));
        const V hinge={join,zbase(join)+p.y-zbase(p.x)};
        const V armFree=hinge*((1.-s)*fade(dWall/(4.*R)));
        const V armTube=p*fade(std::max(0.,dTube-2.*h)/(4.*R));
        const double armAway=rod>0. ? fade(std::max(0.,4.*R-dRod)/(4.*R)) : 1.;
        const V arm=(armTube*(1.-tissue)+armFree*tissue)*(rigidCut*armAway);
        return {p,arm,up*s,up*t,up*t*(2.*s-1.)};
    }
};

// Per-unit-span membrane virtual work. q = [hem excursion, symmetric bow,
// antisymmetric bow, rolling arc length]. CAD is the balanced unloaded state.
// Projection in span: a sine between ribs, quarter-sine at the open tip.
// The separate line term connects the hem to the two actual line ties.
struct Sheet
{
    const Params& d;
    explicit Sheet(const Params& value) : d(value) {}

    Q residual(const Q& q,const Q& q0,const Q& v0,const Q& force,
               const Rigid& frame,double dt,Mat* inertia=nullptr) const
    {
        Q result{}, v{}, a{};
        for (int i=0;i<nMode;++i)
        {
            result[i]=-force[i];
            v[i]=(q[i]-q0[i])/dt;
            a[i]=(v[i]-v0[i])/dt;
        }
        const double angle=q[3]/d.R;
        const V contact={d.join,d.zbase(d.join)+d.h/2.};
        const V turned=contact.rot(angle);
        const V diff=turned-contact;
        const V roll=turned.perp()*(1./d.R);
        const double length=d.L-d.join;
        const double wave=(d.tip?0.5:1.)*pi/d.bay;
        const double k2=sq(wave);
        const double spanShape=std::sin(wave*d.bay*d.position);
        const double stretchProjection=.75/sq(spanShape);
        const double shearProjection=.25/sq(spanShape);
        const int count=48;
        for (int n=0;n<count;++n)
        {
            const double s=(n+.5)/count, x=d.join+s*length;
            const double dz=4.*d.rise*(1.-2.*x/d.L)/d.L;
            const double ds=length*std::sqrt(1.+sq(dz));
            const double weight=ds/count;
            const double bend=4.*s*(1.-s), grad=4.-8.*s;
            const V x0={x,d.zbase(x)+d.h/2.};
            const V tangent=V{length,dz*length}*(1./ds);
            const V y={0.,1.};
            std::array<V,4> B={{y*s,y*bend,y*(bend*(2.*s-1.)),roll*(1.-s)}};
            std::array<V,4> H={{y*(1./ds),y*(grad/ds),
                              y*((grad*(2.*s-1.)+2.*bend)/ds),roll*(-1./ds)}};
            V u=diff*(1.-s), slope=diff*(-1./ds), vel={0.,0.},acc={0.,0.};
            for (int i=0;i<4;++i)
            {
                if (i!=3)
                {
                    u=u+B[i]*q[i];
                    slope=slope+H[i]*q[i];
                }
                vel=vel+B[i]*v[i];
                acc=acc+B[i]*a[i];
            }
            const V position=x0+u;
            acc=acc-turned*((1.-s)*sq(v[3]/d.R));
            acc=acc+V{0.,frame.hdd}.rot(frame.pitch)
                  -position.perp()*frame.acc-position*sq(frame.rate)-vel.perp()*(2.*frame.rate);
            // Axial compression is released rather than assigning a textile
            // a fictitious compressive load. Prestress balances the CAD profile.
            const double axial=tangent.dot(slope)+.5*slope.dot(slope);
            const double increment=std::max(-d.Tc,d.eh*axial);
            const V tang=tangent+slope;
            const V axialStress=slope*d.Tc+tang*increment;
            const double spanIncrement=.5*d.eh*k2*stretchProjection*u.dot(u);
            const V spanStress=u*((d.Ts+spanIncrement)*k2);
            // Project in-plane shear and nonlinear cross-strain separately.
            const double shear0=d.gh*k2*tangent.dot(u);
            const double shear1=d.gh*k2*shearProjection*slope.dot(u);
            for (int i=0;i<4;++i)
            {
                const double elastic=H[i].dot(axialStress)+B[i].dot(spanStress)
                    +shear0*tangent.dot(B[i])+shear1*(slope.dot(B[i])+H[i].dot(u));
                result[i]+=weight*(d.mu*B[i].dot(acc)+elastic);
                if (inertia)
                {
                    for (int j=0;j<4;++j)
                    {
                        (*inertia)[i][j]+=weight*B[i].dot(B[j]);
                    }
                }
            }
        }
        // The no-slip hem and cord share q[0]; no independent sliding DOF.
        result[0]+=d.line*sq(pi/d.bay)*q[0];
        const double wrapMass=2.*pi*d.R*d.mu;
        result[3]+=wrapMass*(a[3]-d.R*frame.acc);
        return result;
    }

    Q correction(const Q& q,const Q& old,const Q& velocity,const Q& load,
                 const Rigid& driving,double dt) const
    {
        Mat metric{}, A{};
        Q b=residual(q,old,velocity,load,driving,dt,&metric);
        const double eps=1.e-8*d.L;
        const double fluidEstimate=pi*d.rho*d.L/4.;
        for (int j=0;j<nMode;++j)
        {
            Q forward=q,backward=q;
            forward[j]+=eps;
            backward[j]-=eps;
            const Q r1=residual(forward,old,velocity,load,driving,dt);
            const Q r0=residual(backward,old,velocity,load,driving,dt);
            for (int i=0;i<nMode;++i)
            {
                // Added-fluid inertia only preconditions the interface increment;
                // it is NOT an extra physical mass in the converged residual.
                A[i][j]=(r1[i]-r0[i])/(2.*eps)+fluidEstimate*metric[i][j]/sq(dt);
            }
        }
        for (int i=0;i<nMode;++i)
        {
            int k=i;
            for (int j=i+1;j<nMode;++j)
            {
                if (std::abs(A[j][i])>std::abs(A[k][i])) k=j;
            }
            std::swap(A[k],A[i]);
            std::swap(b[k],b[i]);
            if (!(std::abs(A[i][i])>1.e-12))
            {
                FatalErrorInFunction << "SINGLE_SAIL_REJECT singular tangent" << exit(FatalError);
            }
            for (int j=i+1;j<nMode;++j)
            {
                const double mult=A[j][i]/A[i][i];
                b[j]-=mult*b[i];
                for (int l=i;l<nMode;++l) A[j][l]-=mult*A[i][l];
            }
        }
        Q step{};
        for (int i=nMode-1;i>=0;--i)
        {
            double r=-b[i];
            for (int j=i+1;j<nMode;++j) r-=A[i][j]*step[j];
            step[i]=r/A[i][i];
        }
        return step;
    }
};
} // namespace bird3

class singleSail final : public points0MotionSolver
{
    using V = bird3::V;
    using Q = bird3::Q;
    using Basis = bird3::Basis;
    using Rigid = bird3::Rigid;

    const fvMesh& fluid_;
    const bird3::Params d_;
    const bird3::Sheet sheet_;
    const Rigid zero_;
    std::vector<Basis> modes_;
    Q q_{}, vel_{}, base_{}, baseVel_{};
    label index_ = -1;
    label outer_ = 0;
    double stamp_ = 0.;
    double orientation_ = 0.;

    static V unrotate(const point& p, double angle)
    {
        return V{p.x(),p.y()}.rot(angle);
    }

    // Checkpoint belongs to the native time directory of EACH MPI partition.
    // It is rewritten at each outer correction and checked after the write ends.
    void store() const
    {
        const fileName path = mesh().time().timePath();
        Foam::mkDir(path);
        const fileName output = path/"sailState.dat";
        std::ofstream file(output.c_str(),std::ios::out | std::ios::trunc);
        file << std::setprecision(17) << stamp_ << ' ' << outer_;
        for (double a:q_) file << ' ' << a;
        for (double a:vel_) file << ' ' << a;
        file << '\n';
        file.flush();
        if (!file)
        {
            FatalErrorInFunction << "Cannot persist sail restart state " << output
                                << exit(FatalError);
        }
    }

    void restore()
    {
        stamp_=mesh().time().value();
        if (stamp_>1.e-12)
        {
            const fileName input = mesh().time().timePath()/"sailState.dat";
            std::ifstream file(input.c_str());
            double checkpoint=-1.;
            int iterations=-1;
            file >> checkpoint >> iterations;
            for (double& a:q_) file >> a;
            for (double& a:vel_) file >> a;
            if (!file || std::abs(checkpoint-stamp_)>1.e-9 || iterations<1)
            {
                FatalErrorInFunction << "Bad or absent fabric restart at " << input
                                    << exit(FatalError);
            }
        }
        orientation_ = d_.driver(stamp_).pitch;
    }

    // Force from fluid onto the wall in SI. The wall normals of the two
    // wetted surfaces oppose each other. Integrate, do not add magnitudes.
    Q traction() const
    {
        const auto& p = fluid_.lookupObject<volScalarField>("p");
        const auto& U = fluid_.lookupObject<volVectorField>("U");
        Q rhs{};
        forAll(fluid_.boundary(), patchID)
        {
            const auto& patch = fluid_.boundary()[patchID];
            const word& name = patch.name();
            if (name!="clothUpper" && name!="clothLower" && name!="hem" && name!="sleeve")
            {
                continue;
            }
            const scalarField& pressure=p.boundaryField()[patchID];
            const auto derivative=U.boundaryField()[patchID].snGrad();
            const vectorField& cut=patch.Sf();
            forAll(cut,faceID)
            {
                const scalar area=mag(cut[faceID]);
                const vector normal=cut[faceID]/area;
                const vector grad=derivative()[faceID];
                const vector viscous=grad-normal*(normal&grad);
                const vector load=(pressure[faceID]*cut[faceID]-d_.nu*area*viscous)*(d_.rho/d_.depth);
                const V local=V{load.x(),load.y()}.rot(orientation_);
                const auto& f=mesh().faces()[patch.start()+faceID];
                forAll(f,corner)
                {
                    const auto weights=modes_[f[corner]].derivatives(q_,d_.R);
                    for (int j=0;j<4;++j)
                    {
                        rhs[j]+=local.dot(weights[j])/double(f.size());
                    }
                }
            }
        }
        for (double& value:rhs) Foam::reduce(value,sumOp<scalar>());
        return rhs;
    }

public:
    TypeName("singleSail");

    singleSail(const polyMesh& m,const IOdictionary& dict)
    :
        points0MotionSolver(m,dict,typeName),
        fluid_(refCast<const fvMesh>(m)),
        d_(coeffDict()),sheet_(d_),zero_(d_.driver(0.))
    {
        modes_.reserve(points0_.size());
        forAll(points0_,i)
        {
            modes_.push_back(d_.modes(unrotate(points0_[i],zero_.pitch)));
        }
        restore();
    }

    void solve() override
    {
        const Time& clock=mesh().time();
        const double dt=clock.deltaTValue();
        // Save the previous *physical* step once. PIMPLE correctors iterate
        // the same endpoint; never integrate the fabric several times per dt.
        if (index_!=clock.timeIndex())
        {
            index_=clock.timeIndex();
            base_=q_;
            baseVel_=vel_;
            outer_=0;
        }
        ++outer_;
        const Rigid frame=d_.driver(clock.value());
        const Q load=traction();
        const Q delta=sheet_.correction(q_,base_,baseVel_,load,frame,dt);
        double mismatch=0.;
        double inc=0.;
        for (int j=0;j<4;++j)
        {
            if (!std::isfinite(delta[j]))
            {
                FatalErrorInFunction << "SINGLE_SAIL_REJECT nonfinite displacement" << exit(FatalError);
            }
            mismatch=std::max(mismatch,std::abs(delta[j]));
            q_[j]+=0.70*delta[j];
            vel_[j]=(q_[j]-base_[j])/dt;
            inc=std::max(inc,std::abs(q_[j]-base_[j]));
        }
        stamp_=clock.value();
        orientation_=frame.pitch;
        const double rollAngle=q_[3]/d_.R;
        if (std::abs(rollAngle)>.40 || std::abs(q_[0])>.12*d_.L
            || std::abs(q_[1])>.10*d_.L || std::abs(q_[2])>.10*d_.L || inc>.015*d_.L)
        {
            FatalErrorInFunction << "SINGLE_SAIL_REJECT modal envelope" << exit(FatalError);
        }
        if (d_.rod>0.)
        {
            const V here={d_.rod,d_.zbase(d_.rod)};
            const V down=d_.modes(here).position(q_,d_.R);
            if (down.y < 0.00125)
            {
                FatalErrorInFunction << "SINGLE_SAIL_REJECT diagonal clearance" << exit(FatalError);
            }
        }
        if (clock.writeTime()) store();
        if (Pstream::master())
        {
            Info<< "SailFSI " << outer_ << ' ' << q_[0] << ' ' << q_[1] << ' '
                << q_[2] << ' ' << q_[3] << ' ' << mismatch << ' ' << inc << ' '
                << load[0] << ' ' << load[1] << ' ' << load[2] << ' ' << load[3] << nl;
        }
    }

    tmp<pointField> curPoints() const override
    {
        const Rigid d=d_.driver(stamp_);
        auto result=tmp<pointField>::New(points0_);
        pointField& target=result.ref();
        forAll(target,i)
        {
            const V deformed=modes_[i].position(q_,d_.R).rot(-d.pitch);
            target[i].x()=deformed.x;
            target[i].y()=deformed.y+d.h-zero_.h;
        }
        // Signed area of every triangular end-face protects the actual
        // flexed mesh. No topology change or remeshing is allowed mid-cycle.
        forAll(mesh().faces(),i)
        {
            const auto& face=mesh().faces()[i];
            if (face.size()!=3) continue;
            const auto p=face[0],q=face[1],r=face[2];
            const double before=((points0_[q]-points0_[p])^(points0_[r]-points0_[p])).z();
            const double after=((target[q]-target[p])^(target[r]-target[p])).z();
            if (!std::isfinite(after) || std::abs(before)<1.e-24 || after/before<0.22)
            {
                FatalErrorInFunction << "SINGLE_SAIL_REJECT element area" << exit(FatalError);
            }
        }
        return result;
    }
};

defineTypeNameAndDebug(singleSail,0);
addToRunTimeSelectionTable(motionSolver,singleSail,dictionary);
} // namespace Foam
