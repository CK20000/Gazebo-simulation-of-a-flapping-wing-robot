// Look of the ornithopter control panel: the dark palette of the original panel (#2E2E2E / #4A4A4A,
// white text) with two accent colours for the research widgets.
#ifndef ORNITHOPTER_PANEL_STYLE_H
#define ORNITHOPTER_PANEL_STYLE_H

#include <QColor>
#include <QString>

namespace panel_style
{
// Colours shared by the stylesheet, the painted instruments and the plots.
inline const QColor kBackground(0x2E, 0x2E, 0x2E);
inline const QColor kPanel(0x3A, 0x3A, 0x3A);
inline const QColor kRaised(0x4A, 0x4A, 0x4A);
inline const QColor kText(0xFF, 0xFF, 0xFF);
inline const QColor kDimText(0xA8, 0xA8, 0xA8);
inline const QColor kAccent(0x2E, 0xC4, 0xB6);   // teal: commands, live values
inline const QColor kWarm(0xFF, 0x9F, 0x1C);     // amber: setpoints, highlights
inline const QColor kGood(0x4C, 0xD9, 0x64);
inline const QColor kBad(0xFF, 0x5A, 0x5F);
inline const QColor kSky(0x3A, 0x7C, 0xA5);
inline const QColor kGround(0x7A, 0x5C, 0x3E);

// "inline" (C++17): this header is included by more than one translation unit.
inline const QString kStyleSheet = R"(
    QWidget {
        background-color: #2E2E2E;
        color: #FFFFFF;
        font-size: 10pt;
    }
    QMainWindow, QStatusBar {
        background-color: #2E2E2E;
    }
    QGroupBox {
        border: 1px solid #555555;
        border-radius: 6px;
        margin-top: 12px;
        padding-top: 6px;
    }
    QGroupBox::title {
        subcontrol-origin: margin;
        left: 10px;
        padding: 0 4px;
        color: #2EC4B6;
    }
    QPushButton {
        background-color: #4A4A4A;
        color: #FFFFFF;
        border: none;
        border-radius: 4px;
        padding: 6px 12px;
    }
    QPushButton:hover {
        background-color: #555555;
    }
    QPushButton:pressed {
        background-color: #666666;
    }
    QPushButton:checked {
        background-color: #2EC4B6;
        color: #101010;
    }
    QPushButton#recordButton:checked {
        background-color: #FF5A5F;
        color: #FFFFFF;
    }
    ColorButton {
        color: #000000;
        border: none;
        border-radius: 4px;
        padding: 6px 12px;
        font-weight: bold;
    }
    QTabWidget::pane {
        border: 1px solid #555555;
        border-radius: 4px;
    }
    QTabBar::tab {
        background-color: #3A3A3A;
        color: #A8A8A8;
        padding: 7px 22px;
        border-top-left-radius: 4px;
        border-top-right-radius: 4px;
        margin-right: 2px;
    }
    QTabBar::tab:selected {
        background-color: #4A4A4A;
        color: #FFFFFF;
        border-bottom: 2px solid #2EC4B6;
    }
    QSlider::groove:vertical {
        background: #3A3A3A;
        width: 8px;
        border-radius: 4px;
    }
    QSlider::handle:vertical {
        background: #2EC4B6;
        height: 18px;
        margin: 0 -7px;
        border-radius: 5px;
    }
    QSlider::groove:horizontal {
        background: #3A3A3A;
        height: 8px;
        border-radius: 4px;
    }
    QSlider::handle:horizontal {
        background: #2EC4B6;
        width: 18px;
        margin: -7px 0;
        border-radius: 5px;
    }
    QDoubleSpinBox, QSpinBox, QLineEdit {
        background-color: #3A3A3A;
        border: 1px solid #555555;
        border-radius: 3px;
        padding: 2px 4px;
    }
    QTableWidget {
        background-color: #333333;
        gridline-color: #4A4A4A;
        border: 1px solid #555555;
    }
    QHeaderView::section {
        background-color: #3A3A3A;
        color: #A8A8A8;
        border: none;
        padding: 4px;
    }
    QCheckBox::indicator {
        width: 14px;
        height: 14px;
    }
    QLabel#titleLabel {
        font-size: 16pt;
        font-weight: bold;
        color: #FFFFFF;
    }
    QLabel#modeLabel, QLabel#clockLabel, QLabel#linkLabel {
        background-color: #3A3A3A;
        border-radius: 4px;
        padding: 4px 10px;
        font-weight: bold;
    }
    QLabel[role="value"] {
        font-family: "DejaVu Sans Mono", "Consolas", monospace;
        font-size: 12pt;
        color: #2EC4B6;
    }
    QLabel[role="caption"] {
        color: #A8A8A8;
    }
)";
}  // namespace panel_style

#endif
