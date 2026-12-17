"""Look and small widgets shared by the screens."""

import tempfile
from pathlib import Path

from PySide6 import QtWidgets
from PySide6.QtCore import Qt

INK, MUTED, ACCENT, OK, WARN, DANGER = "#1f2937", "#6b7280", "#2563eb", "#16a34a", "#ea580c", "#dc2626"
COLOURS = ["#2563eb", "#dc2626", "#16a34a", "#9333ea", "#ea580c", "#0891b2", "#be185d", "#65a30d"]
DIALOG_STYLE = "QDialog { background: #ffffff; }"   # light also under a dark Windows theme

STYLE = f"""
QMainWindow, QWidget#root {{ background: #f3f5f9; }}
QWidget {{ color: {INK}; font-family: "Segoe UI"; font-size: 9pt; }}
QFrame#topbar {{ background: #ffffff; border-bottom: 1px solid #e3e7ee; }}
QLabel#appTitle {{ font-size: 12pt; font-weight: 600; }}
QFrame#panel, QFrame#card {{ background: #ffffff; border: 1px solid #e3e7ee; border-radius: 10px; }}
QLabel#stepTitle, QLabel#sectionTitle {{ font-size: 11pt; font-weight: 600; }}
QLabel#muted {{ color: {MUTED}; }}
QLabel#badge {{ background: #eef2f7; border-radius: 8px; padding: 3px 8px; }}
QLabel#bigValue {{ font-size: 14pt; font-weight: 600; }}
QLabel#banner {{ border-radius: 8px; padding: 8px 10px; }}
QPushButton {{ background: #ffffff; border: 1px solid #cfd6e0; border-radius: 7px; padding: 4px 10px; }}
QPushButton:hover {{ background: #f1f4f9; }}
QPushButton:disabled {{ color: #a0a8b4; background: #f5f6f8; border-color: #e3e7ee; }}
QPushButton#primary {{ background: {ACCENT}; color: white; border: none; font-weight: 600; }}
QPushButton#primary:hover {{ background: #1d4ed8; }}
QPushButton#primary:disabled {{ background: #a8bdf0; color: #eef2ff; }}
QPushButton#danger {{ background: {DANGER}; color: white; border: none; font-weight: 700; }}
QPushButton#danger:hover {{ background: #b91c1c; }}
QListWidget, QTableWidget {{ background: #ffffff; border: 1px solid #e3e7ee; border-radius: 8px; }}
QListWidget::item {{ padding: 6px 4px; border-bottom: 1px solid #f0f2f6; }}
QListWidget::item:selected {{ background: #e8efff; color: {INK}; }}
QHeaderView::section {{ background: #f6f8fb; border: none; border-bottom: 1px solid #e3e7ee; padding: 4px; font-weight: 600; }}
QSpinBox, QDoubleSpinBox, QComboBox {{ background: #ffffff; border: 1px solid #cfd6e0; border-radius: 6px; padding: 3px 6px; min-height: 22px; }}
QAbstractSpinBox::up-button, QAbstractSpinBox::down-button {{ subcontrol-origin: border; width: 20px; background: #f6f8fb;
    border-left: 1px solid #e3e7ee; }}
QAbstractSpinBox::up-button {{ subcontrol-position: top right; border-top-right-radius: 6px; }}
QAbstractSpinBox::down-button {{ subcontrol-position: bottom right; border-bottom-right-radius: 6px; }}
QAbstractSpinBox::up-button:hover, QAbstractSpinBox::down-button:hover {{ background: #e8efff; }}
QAbstractSpinBox::up-arrow {{ image: url(UP_SVG); width: 9px; height: 9px; }}
QAbstractSpinBox::down-arrow {{ image: url(DOWN_SVG); width: 9px; height: 9px; }}
QComboBox::drop-down {{ border: none; width: 22px; }}
QComboBox::down-arrow {{ image: url(DOWN_SVG); width: 10px; height: 10px; }}
QComboBox QAbstractItemView {{ background: #ffffff; color: {INK}; border: 1px solid #cfd6e0; outline: 0;
    selection-background-color: #e8efff; selection-color: {INK}; }}
QComboBox QAbstractItemView::item {{ min-height: 24px; padding: 2px 8px; color: {INK}; background: #ffffff; }}
QComboBox QAbstractItemView::item:selected, QComboBox QAbstractItemView::item:hover {{ background: #e8efff; color: {INK}; }}
QToolTip {{ background: #ffffff; color: {INK}; border: 1px solid #cfd6e0; padding: 4px; }}
QTableWidget {{ font-size: 9pt; }}
QProgressBar {{ border: 1px solid #cfd6e0; border-radius: 6px; background: #eef2f7; text-align: center; height: 16px; }}
QProgressBar::chunk {{ background: {ACCENT}; border-radius: 6px; }}
QToolButton#fold {{ border: none; font-size: 11pt; font-weight: 600; }}
QCheckBox {{ spacing: 7px; }}
QCheckBox::indicator, QListWidget::indicator {{ width: 15px; height: 15px; border: 1px solid #9ca3af; border-radius: 4px;
    background: #ffffff; }}
QCheckBox::indicator:hover {{ border-color: {ACCENT}; }}
QCheckBox::indicator:checked, QListWidget::indicator:checked {{ background: {ACCENT}; border-color: {ACCENT};
    image: url(CHECK_SVG); }}
QStatusBar {{ background: #ffffff; border-top: 1px solid #e3e7ee; }}
QScrollArea {{ border: none; background: transparent; }}
QScrollBar:horizontal {{ background: #f3f5f9; height: 12px; border: none; }}
QScrollBar:vertical {{ background: #f3f5f9; width: 12px; border: none; }}
QScrollBar::handle {{ background: #c7ced9; border-radius: 5px; min-width: 30px; min-height: 30px; }}
QScrollBar::add-line, QScrollBar::sub-line {{ width: 0px; height: 0px; }}
"""


def app_style():
    """STYLE with its icons written to the temp folder (Qt style sheets take icons only as files)."""
    tmp = Path(tempfile.gettempdir())
    icons = {"CHECK_SVG": ("check", "M3.5 8.5l3 3 6-7", "white", 2.2), "UP_SVG": ("up", "M3 10l5-5 5 5", "#4b5563", 2),
             "DOWN_SVG": ("down", "M3 6l5 5 5-5", "#4b5563", 2)}
    style = STYLE
    for key, (name, d, colour, width) in icons.items():
        p = tmp / f"ele340_{name}.svg"
        p.write_text(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 16 16"><path d="{d}" fill="none" '
                     f'stroke="{colour}" stroke-width="{width}" stroke-linecap="round" stroke-linejoin="round"/></svg>')
        style = style.replace(key, p.as_posix())
    return style


def muted(text=""):
    """A grey, word-wrapped rich-text label."""
    lbl = QtWidgets.QLabel(text)
    lbl.setObjectName("muted")
    lbl.setWordWrap(True)
    lbl.setTextFormat(Qt.RichText)
    return lbl


class Banner(QtWidgets.QLabel):
    """A coloured message line; hidden while empty."""
    COLOURS = {"ok": ("#e9f8ee", "#166534"), "warn": ("#fff4e5", "#92400e"), "error": ("#fdecec", "#991b1b"),
               "info": ("#eef4ff", "#1e3a8a")}

    def __init__(self):
        """Creates the banner hidden."""
        super().__init__()
        self.setObjectName("banner")
        self.setWordWrap(True)
        self.setVisible(False)

    def show_text(self, text, kind="info"):
        """Shows text in the colours of kind (ok, warn, error, info); empty text hides the banner."""
        bg, fg = self.COLOURS[kind]
        self.setStyleSheet(f"QLabel#banner {{ background: {bg}; color: {fg}; }}")
        self.setText(text)
        self.setVisible(bool(text))


def card(title, fold=False):
    """A white card with a title; fold=True makes the title a ▾/▸ button that hides the rest."""
    f = QtWidgets.QFrame()
    f.setObjectName("card")
    lay = QtWidgets.QVBoxLayout(f)
    lay.setContentsMargins(12, 10, 12, 12)
    lay.setSpacing(7)
    if not fold:
        t = QtWidgets.QLabel(title)
        t.setObjectName("stepTitle")
        lay.addWidget(t)
        return f, lay
    body = QtWidgets.QWidget()
    inner = QtWidgets.QVBoxLayout(body)
    inner.setContentsMargins(0, 0, 0, 0)
    inner.setSpacing(7)
    lay.addWidget(fold_button(title, body))
    lay.addWidget(body)
    return f, inner


def fold_button(text, target, open_=True):
    """A ▾/▸ button that shows or hides target; open_ sets whether it starts open."""
    b = QtWidgets.QToolButton()
    b.setObjectName("fold")
    b.setCheckable(True)

    def show(on):
        """Sets the arrow and shows or hides the target."""
        b.setText(("▾ " if on else "▸ ") + text)
        target.setVisible(on)
    b.toggled.connect(show)
    b.setChecked(open_)
    show(open_)
    return b


def dspin(lo, hi, val, step, decimals):
    """A decimal spin box with range, start value, step and decimals."""
    w = QtWidgets.QDoubleSpinBox()
    w.setRange(lo, hi)
    w.setDecimals(decimals)
    w.setValue(val)
    w.setSingleStep(step)
    w.setMinimumWidth(70)
    return w


def button(text, tip="", slot=None, kind=None, height=None):
    """A push button with a tooltip, an optional style kind and height, and slot called on click."""
    b = QtWidgets.QPushButton(text)
    b.setToolTip(tip)
    if kind:
        b.setObjectName(kind)
    if height:
        b.setMinimumHeight(height)
    if slot:
        b.clicked.connect(lambda _=False: slot())
    return b


def restyle(w, kind):
    """Changes a widget's style kind (object name) and applies the style sheet again."""
    w.setObjectName(kind)
    w.style().unpolish(w)
    w.style().polish(w)


def left_column(width):
    """A fixed-width column that scrolls on small screens: (scroll area to add, layout to fill)."""
    inner = QtWidgets.QWidget()
    inner.setObjectName("root")
    inner.setFixedWidth(width)
    lay = QtWidgets.QVBoxLayout(inner)
    lay.setContentsMargins(0, 0, 0, 0)
    lay.setSpacing(6)
    scroll = QtWidgets.QScrollArea()
    scroll.setWidget(inner)
    scroll.setWidgetResizable(True)
    scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
    scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
    scroll.setFixedWidth(width + 14)
    scroll.viewport().setAutoFillBackground(False)
    return scroll, lay


def panel():
    """The white chart panel: (frame, layout to fill)."""
    f = QtWidgets.QFrame()
    f.setObjectName("panel")
    lay = QtWidgets.QVBoxLayout(f)
    lay.setContentsMargins(6, 6, 6, 6)
    return f, lay


def screen(w):
    """A screen's row: the left column and the chart panel."""
    w.setObjectName("root")
    h = QtWidgets.QHBoxLayout(w)
    h.setContentsMargins(6, 6, 6, 6)
    h.setSpacing(6)
    return h


def plot(label, bottom=None):
    """A pyqtgraph plot with a light grid, the left axis label and an optional bottom label."""
    import pyqtgraph as pg
    p = pg.PlotWidget()
    p.showGrid(x=True, y=True, alpha=0.15)
    p.setLabel("left", label)
    p.getAxis("left").setWidth(52)
    p.getAxis("left").enableAutoSIPrefix(False)
    if bottom:
        p.setLabel("bottom", bottom)
    return p


def legend(p):
    """Adds a semi-transparent legend at the top right of plot p and returns it."""
    import pyqtgraph as pg
    return p.addLegend(offset=(-8, 8), labelTextSize="8pt", brush=pg.mkBrush(255, 255, 255, 215),
                       pen=pg.mkPen("#e3e7ee"))
