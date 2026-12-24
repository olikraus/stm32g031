import os
import matplotlib
os.environ.pop("DBUS_SESSION_BUS_ADDRESS", None)
matplotlib.use("Agg")

import schemdraw
import schemdraw.elements as elm

def create_master_schematic():
    base_dir = os.path.dirname(os.path.abspath(__file__))
    svg_path = os.path.join(base_dir, "train_master_system.svg")
    png_path = os.path.join(base_dir, "train_master_system.png")

    with schemdraw.Drawing(file=svg_path, show=False, dpi=300) as d:
        d.config(unit=2.0, fontsize=10, font="sans-serif", lw=1.5)

        # -------------------------------------------------------------
        # 1. WeAct STM32G031 Breakout Board (Top Left, size=(7.0, 10.0))
        # -------------------------------------------------------------
        weact_pins_left = [
            elm.IcPin(name="PB7 / I2C1_SDA (1)", pin="1", side="left", slot="10/10", anchorname="p1"),
            elm.IcPin(name="PC14 (2)", pin="2", side="left", slot="9/10"),
            elm.IcPin(name="PC15 (3)", pin="3", side="left", slot="8/10"),
            elm.IcPin(name="3V3 (4)", pin="4", side="left", slot="7/10", anchorname="p4"),
            elm.IcPin(name="GND (5)", pin="5", side="left", slot="6/10", anchorname="p5"),
            elm.IcPin(name="NRST (6)", pin="6", side="left", slot="5/10"),
            elm.IcPin(name="PA0 / LCD_DC (7)", pin="7", side="left", slot="4/10", anchorname="p7"),
            elm.IcPin(name="PA1 / LCD_MOSI (8)", pin="8", side="left", slot="3/10", anchorname="p8"),
            elm.IcPin(name="PA2 / LCD_SCK (9)", pin="9", side="left", slot="2/10", anchorname="p9"),
            elm.IcPin(name="PA3 / LCD_CS (10)", pin="10", side="left", slot="1/10", anchorname="p10"),
        ]
        
        weact_pins_right = [
            elm.IcPin(name="PB6 / I2C_SCL (20)", pin="20", side="right", slot="10/10", anchorname="p20"),
            elm.IcPin(name="PA12 (19)", pin="19", side="right", slot="9/10"),
            elm.IcPin(name="PA11 (18)", pin="18", side="right", slot="8/10"),
            elm.IcPin(name="PA8 / ENC_A (17)", pin="17", side="right", slot="7/10", anchorname="p17"),
            elm.IcPin(name="PA7 / ENC_B (16)", pin="16", side="right", slot="6/10", anchorname="p16"),
            elm.IcPin(name="PA6 / ENC_SW (15)", pin="15", side="right", slot="5/10", anchorname="p15"),
            elm.IcPin(name="PA5 (14)", pin="14", side="right", slot="4/10"),
            elm.IcPin(name="PA4 / LCD_RES (13)", pin="13", side="right", slot="3/10", anchorname="p13"),
            elm.IcPin(name="5V (12)", pin="12", side="right", slot="2/10", anchorname="p12"),
            elm.IcPin(name="GND (11)", pin="11", side="right", slot="1/10", anchorname="p11"),
        ]

        weact = elm.Ic(
            size=(7.0, 10.0),
            pins=weact_pins_left + weact_pins_right
        )
        weact.side("left", label_size=10, pinlabel_size=10)
        weact.side("right", label_size=10, pinlabel_size=10)
        weact.label("Train Master\nWeAct STM32G031\nCore Board", fontsize=10, font="sans-serif")
        d += weact

        # -------------------------------------------------------------
        # 2. KY-040 Rotary Encoder Module (Top Right, placed at X=16.0, Y=2.5)
        # -------------------------------------------------------------
        ky_pins_left = [
            elm.IcPin(name="CLK", pin="1", side="left", slot="3/3", anchorname="ky_p1"),
            elm.IcPin(name="DT", pin="2", side="left", slot="2/3", anchorname="ky_p2"),
            elm.IcPin(name="SW", pin="3", side="left", slot="1/3", anchorname="ky_p3"),
        ]
        ky_pins_right = [
            elm.IcPin(name="+ (VCC)", pin="4", side="right", slot="2/2", anchorname="ky_p4"),
            elm.IcPin(name="GND", pin="5", side="right", slot="1/2", anchorname="ky_p5"),
        ]

        ky = elm.Ic(
            size=(5.0, 5.0),
            pins=ky_pins_left + ky_pins_right
        )
        ky.at((16.0, 2.5))
        ky.side("left", label_size=10, pinlabel_size=10)
        ky.side("right", label_size=10, pinlabel_size=10)
        ky.label("KY-040\nRotary Encoder\nModule", fontsize=10, font="sans-serif")
        d += ky

        # -------------------------------------------------------------
        # 3. ST75256 LCD Module (Placed at X=0.2, Y=-10.1)
        # -------------------------------------------------------------
        lcd_pins_top = [
            elm.IcPin(name="ROM-IN", pin="1", side="top", slot="1/20", anchorname="lcd_p1"),
            elm.IcPin(name="ROM-OUT", pin="2", side="top", slot="2/20", anchorname="lcd_p2"),
            elm.IcPin(name="ROM-SCK", pin="3", side="top", slot="3/20", anchorname="lcd_p3"),
            elm.IcPin(name="ROM-CS", pin="4", side="top", slot="4/20", anchorname="lcd_p4"),
            elm.IcPin(name="LEDA", pin="5", side="top", slot="5/20", anchorname="lcd_p5"),
            elm.IcPin(name="VSS", pin="6", side="top", slot="6/20", anchorname="lcd_p6"),
            elm.IcPin(name="VDD", pin="7", side="top", slot="7/20", anchorname="lcd_p7"),
            elm.IcPin(name="RS(A0)", pin="8", side="top", slot="8/20", anchorname="lcd_p8"),
            elm.IcPin(name="RES", pin="9", side="top", slot="9/20", anchorname="lcd_p9"),
            elm.IcPin(name="CS#", pin="10", side="top", slot="10/20", anchorname="lcd_p10"),
            elm.IcPin(name="D7", pin="11", side="top", slot="11/20", anchorname="lcd_p11"),
            elm.IcPin(name="D6", pin="12", side="top", slot="12/20", anchorname="lcd_p12"),
            elm.IcPin(name="D5", pin="13", side="top", slot="13/20", anchorname="lcd_p13"),
            elm.IcPin(name="D4", pin="14", side="top", slot="14/20", anchorname="lcd_p14"),
            elm.IcPin(name="D3", pin="15", side="top", slot="15/20", anchorname="lcd_p15"),
            elm.IcPin(name="D2", pin="16", side="top", slot="16/20", anchorname="lcd_p16"),
            elm.IcPin(name="D1", pin="17", side="top", slot="17/20", anchorname="lcd_p17"),
            elm.IcPin(name="D0(SCK)", pin="18", side="top", slot="18/20", anchorname="lcd_p18"),
            elm.IcPin(name="E", pin="19", side="top", slot="19/20", anchorname="lcd_p19"),
            elm.IcPin(name="R/W", pin="20", side="top", slot="20/20", anchorname="lcd_p20"),
        ]

        lcd = elm.Ic(
            size=(22.0, 4.0),
            pins=lcd_pins_top
        )
        lcd.at((0.2, -10.1))
        lcd.side("top", label_size=10, pinlabel_size=10)
        lcd.label("ST75256 LCD Module\n(240x160 SPI / Serial)", fontsize=10, font="sans-serif")
        d += lcd

        # -------------------------------------------------------------
        # 4. Power & Ground Terminals for WeAct
        # -------------------------------------------------------------
        d += elm.Line().left(0.8).at(weact.p4)
        d += elm.Dot(open=True).label("+3.3V", loc="left")

        d += elm.Line().left(0.8).at(weact.p5)
        d += elm.Ground()

        d += elm.Line().right(0.8).at(weact.p12)
        d += elm.Dot(open=True).label("+5V", loc="right")

        d += elm.Line().right(0.8).at(weact.p11)
        d += elm.Ground()

        # -------------------------------------------------------------
        # 5. Orthogonal Interconnections (WeAct <-> KY-040)
        # -------------------------------------------------------------
        d += elm.Line().right(2.0).at(weact.p17)
        d += elm.Line().to((weact.p17.x + 2.0, ky.ky_p1.y))
        d += elm.Line().to(ky.ky_p1)

        d += elm.Line().right(2.5).at(weact.p16)
        d += elm.Line().to((weact.p16.x + 2.5, ky.ky_p2.y))
        d += elm.Line().to(ky.ky_p2)

        d += elm.Line().right(3.0).at(weact.p15)
        d += elm.Line().to((weact.p15.x + 3.0, ky.ky_p3.y))
        d += elm.Line().to(ky.ky_p3)

        d += elm.Line().right(1.5).at(ky.ky_p4)
        d += elm.Line().up(2.5)
        d += elm.Dot(open=True).label("+3.3V", loc="right")

        d += elm.Line().right(1.5).at(ky.ky_p5)
        d += elm.Line().down(1.5)
        d += elm.Ground()

        # -------------------------------------------------------------
        # 6. Completely Redesigned Planar Zero-Crossing Routing in the Gap
        # Directly between WeAct bottom (Y = 0.0) and LCD top (Y = -5.6)
        # -------------------------------------------------------------
        # 6.1: LCD_SCK (PA2, weact.p9) -> D0(SCK) (lcd_p18, furthest right pin): Track Y = -2.2
        d += elm.Line().left(1.0).at(weact.p9)
        d += elm.Line().to((-1.5, -2.2))
        d += elm.Line().to((lcd.lcd_p18.x, -2.2))
        d += elm.Line().to(lcd.lcd_p18)

        # 6.2: LCD_MOSI (PA1, weact.p8) -> SDA Bus (D3..D1, pins 15..17): Track Y = -2.8
        d += elm.Line().left(1.5).at(weact.p8)
        d += elm.Line().to((-2.0, -2.8))
        d += elm.Line().to((lcd.lcd_p15.x, -2.8))
        d += elm.Line().to((lcd.lcd_p17.x, -2.8))
        # Drop downs into D3, D2, D1
        d += elm.Line().at(lcd.lcd_p15).to((lcd.lcd_p15.x, -2.8))
        d += elm.Dot()
        d += elm.Line().at(lcd.lcd_p16).to((lcd.lcd_p16.x, -2.8))
        d += elm.Dot()
        d += elm.Line().at(lcd.lcd_p17).to((lcd.lcd_p17.x, -2.8))

        # 6.3: LCD_CS (PA3, weact.p10) -> CS# (lcd_p10): Track Y = -3.4
        d += elm.Line().left(2.0).at(weact.p10)
        d += elm.Line().to((-2.5, -3.4))
        d += elm.Line().to((lcd.lcd_p10.x, -3.4))
        d += elm.Line().to(lcd.lcd_p10)

        # 6.4: LCD_DC (PA0, weact.p7) -> RS (lcd_p8, furthest left pin): Track Y = -4.0
        d += elm.Line().left(2.5).at(weact.p7)
        d += elm.Line().to((-3.0, -4.0))
        d += elm.Line().to((lcd.lcd_p8.x, -4.0))
        d += elm.Line().to(lcd.lcd_p8)

        # -------------------------------------------------------------
        # 7. LCD Power & Ground Connections
        # -------------------------------------------------------------
        # Pins 5 (LEDA) & 7 (VDD) are to the left of RS (Pin 8), clean local rail
        d += elm.Line().up(0.6).at(lcd.lcd_p5)
        d += elm.Dot()
        d += elm.Line().to((lcd.lcd_p7.x, lcd.lcd_p5.y + 0.6))
        d += elm.Line().at(lcd.lcd_p7).to((lcd.lcd_p7.x, lcd.lcd_p5.y + 0.6))
        d += elm.Dot()
        d += elm.Line().up(0.4).at(((lcd.lcd_p5.x + lcd.lcd_p7.x) / 2.0, lcd.lcd_p5.y + 0.6))
        d += elm.Dot(open=True).label("+3.3V", loc="top")

        # Pin 9 (RES) connects straight up to +3.3V
        d += elm.Line().up(0.8).at(lcd.lcd_p9)
        d += elm.Dot(open=True).label("+3.3V", loc="top")

        # Pin 6 (VSS) connects down to Ground
        d += elm.Line().down(1.0).at(lcd.lcd_p6)
        d += elm.Ground()

        d.save(svg_path)
        d.save(png_path)
    print("Train Master perfect gap planar schematic generated successfully.")

if __name__ == "__main__":
    create_master_schematic()
