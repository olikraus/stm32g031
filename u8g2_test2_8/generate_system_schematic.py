import os
import matplotlib
os.environ.pop('DBUS_SESSION_BUS_ADDRESS', None)
matplotlib.use('Agg')

import schemdraw
import schemdraw.elements as elm

def create_system_schematic():
    base_dir = os.path.dirname(os.path.abspath(__file__))
    svg_path = os.path.join(base_dir, 'stm32g0_drv8876_system.svg')
    png_path = os.path.join(base_dir, 'stm32g0_drv8876_system.png')

    with schemdraw.Drawing(file=svg_path, show=False, dpi=300) as d:
        d.config(unit=2.0, fontsize=10, font='sans-serif', lw=1.5)

        # -------------------------------------------------------------
        # 1. WeAct STM32G031 Breakout Board (Left, size=(7.0, 10.0))
        # -------------------------------------------------------------
        weact_pins_left = [
            elm.IcPin(name='PB7 / I2C1_SDA (1)', pin='1', side='left', slot='10/10'),
            elm.IcPin(name='PC14 (2)', pin='2', side='left', slot='9/10'),
            elm.IcPin(name='PC15 (3)', pin='3', side='left', slot='8/10'),
            elm.IcPin(name='3V3 (4)', pin='4', side='left', slot='7/10', anchorname='p4'),
            elm.IcPin(name='GND (5)', pin='5', side='left', slot='6/10', anchorname='p5'),
            elm.IcPin(name='NRST (6)', pin='6', side='left', slot='5/10'),
            elm.IcPin(name='PA0 / Varpot (7)', pin='7', side='left', slot='4/10', anchorname='p7'),
            elm.IcPin(name='PA1 / SDA (8)', pin='8', side='left', slot='3/10', anchorname='p8'),
            elm.IcPin(name='PA2 / SCL (9)', pin='9', side='left', slot='2/10', anchorname='p9'),
            elm.IcPin(name='PA3 / CS (10)', pin='10', side='left', slot='1/10', anchorname='p10'),
        ]
        
        weact_pins_right = [
            elm.IcPin(name='PB6 / I2C1_SCL (20)', pin='20', side='right', slot='10/10'),
            elm.IcPin(name='PA12 [PA10] / USART_RX (19)', pin='19', side='right', slot='9/10'),
            elm.IcPin(name='PA11 [PA9] / USART_TX (18)', pin='18', side='right', slot='8/10'),
            elm.IcPin(name='PA8 / FUT (17)', pin='17', side='right', slot='7/10', anchorname='p17'),
            elm.IcPin(name='PA7 / TIM3_CH2 (16)', pin='16', side='right', slot='6/10', anchorname='p16'),
            elm.IcPin(name='PA6 / TIM3_CH1 (15)', pin='15', side='right', slot='5/10', anchorname='p15'),
            elm.IcPin(name='PA5 / POE (PMODE High) (14)', pin='14', side='right', slot='4/10', anchorname='p14'),
            elm.IcPin(name='PA4 / SEP (13)', pin='13', side='right', slot='3/10', anchorname='p13'),
            elm.IcPin(name='5V (12)', pin='12', side='right', slot='2/10', anchorname='p12'),
            elm.IcPin(name='GND (11)', pin='11', side='right', slot='1/10', anchorname='p11'),
        ]

        weact = elm.Ic(
            size=(7.0, 10.0),
            pins=weact_pins_left + weact_pins_right
        )
        weact.side('left', label_size=10, pinlabel_size=10)
        weact.side('right', label_size=10, pinlabel_size=10)
        weact.label('WeAct STM32G031\nCore Board', fontsize=10, font='sans-serif')
        d += weact

        # -------------------------------------------------------------
        # 2. DRV8876 Breakout Board (Right, size=(7.0, 7.0), placed at (12, 1.0))
        # Left side: top to bottom ascending (Pins 1..7)
        # Right side: bottom to top ascending (Pins 8..14)
        # -------------------------------------------------------------
        drv_pins_left = [
            elm.IcPin(name='VM (12V) [1]', pin='1', side='left', slot='7/7', anchorname='p1'),
            elm.IcPin(name='GND [2]', pin='2', side='left', slot='6/7', anchorname='p2'),
            elm.IcPin(name='IN1 [3]', pin='3', side='left', slot='5/7', anchorname='p3'),
            elm.IcPin(name='IN2 [4]', pin='4', side='left', slot='4/7', anchorname='p4'),
            elm.IcPin(name='POE (PMODE High) [5]', pin='5', side='left', slot='3/7', anchorname='p5'),
            elm.IcPin(name='SEP (nSLEEP) [6]', pin='6', side='left', slot='2/7', anchorname='p6'),
            elm.IcPin(name='VREF [7]', pin='7', side='left', slot='1/7', anchorname='p7'),
        ]

        drv_pins_right = [
            elm.IcPin(name='VM (12V) [14]', pin='14', side='right', slot='7/7', anchorname='p14'),
            elm.IcPin(name='GND [13]', pin='13', side='right', slot='6/7', anchorname='p13'),
            elm.IcPin(name='OUT2 [12]', pin='12', side='right', slot='5/7', anchorname='p12'),
            elm.IcPin(name='OUT1 [11]', pin='11', side='right', slot='4/7', anchorname='p11'),
            elm.IcPin(name='IOE [10]', pin='10', side='right', slot='3/7', anchorname='p10'),
            elm.IcPin(name='FUT (nFAULT) [9]', pin='9', side='right', slot='2/7', anchorname='p9'),
            elm.IcPin(name='CS (IPROPI) [8]', pin='8', side='right', slot='1/7', anchorname='p8'),
        ]

        drv = elm.Ic(
            size=(7.0, 7.0),
            pins=drv_pins_left + drv_pins_right
        )
        drv.at((12, 1.0))
        drv.side('left', label_size=10, pinlabel_size=10)
        drv.side('right', label_size=10, pinlabel_size=10)
        drv.label('DRV8876\nBreakout Board', fontsize=10, font='sans-serif')
        d += drv

        # -------------------------------------------------------------
        # 3. Straight Horizontal Interconnections
        # -------------------------------------------------------------
        # PA7 -> EN (pin 3)
        d += elm.Line().to(drv.p3).at(weact.p16)

        # PA6 -> PH (pin 4)
        d += elm.Line().to(drv.p4).at(weact.p15)

        # PA5 -> POE (pin 5)
        d += elm.Line().to(drv.p5).at(weact.p14)

        # PA4 -> SEP (pin 6)
        d += elm.Line().to(drv.p6).at(weact.p13)

        # -------------------------------------------------------------
        # 4. Orthogonal Routing (FUT Above, CS Underneath)
        # Shifted sufficiently far right (22.5 and 23.3) to clear +12V/GND labels!
        # -------------------------------------------------------------
        # PA8 -> FUT (Pin 9, slot 2/7): Route cleanly ABOVE DRV8876 board
        fut_x_drop = 22.5
        d += elm.Line().right(1.5).at(weact.p17)
        d += elm.Line().to((weact.p17.x + 1.5, 9.2))
        d += elm.Line().to((fut_x_drop, 9.2))
        d += elm.Line().to((fut_x_drop, drv.p9.y))
        d += elm.Line().to(drv.p9)

        # PA3 -> CS (Pin 8, slot 1/7): Route cleanly UNDERNEATH both boards
        cs_x_drop = 23.3
        d += elm.Line().left(0.8).at(weact.p10)
        d += elm.Line().down(1.8)
        d += elm.Line().to((cs_x_drop, -1.3))
        d += elm.Line().to((cs_x_drop, drv.p8.y))
        d += elm.Line().to(drv.p8)

        # -------------------------------------------------------------
        # 5. Power & Ground Terminals (Matching drv8876 style)
        # -------------------------------------------------------------
        # WeAct 3V3 (pin 4)
        d += elm.Line().left(0.8).at(weact.p4)
        d += elm.Dot(open=True).label('+3.3V', loc='left')

        # WeAct GND (pin 5)
        d += elm.Line().left(0.8).at(weact.p5)
        d += elm.Ground()

        # WeAct 5V (pin 12)
        d += elm.Line().right(0.8).at(weact.p12)
        d += elm.Dot(open=True).label('+5V', loc='right')

        # WeAct GND (pin 11)
        d += elm.Line().right(0.8).at(weact.p11)
        d += elm.Ground()

        # DRV8876 VM (+12V, pin 1)
        d += elm.Line().left(0.8).at(drv.p1)
        d += elm.Dot(open=True).label('+12V', loc='left')

        # DRV8876 GND (pin 2)
        d += elm.Line().left(0.8).at(drv.p2)
        d += elm.Ground()

        # DRV8876 VREF (pin 7) -> +3.3V
        d += elm.Line().left(0.8).at(drv.p7)
        d += elm.Dot(open=True).label('+3.3V', loc='left')

        # DRV8876 VM (+12V, pin 14)
        d += elm.Line().right(0.8).at(drv.p14)
        d += elm.Dot(open=True).label('+12V', loc='right')

        # DRV8876 GND (pin 13)
        d += elm.Line().right(0.8).at(drv.p13)
        d += elm.Ground()

        # -------------------------------------------------------------
        # 6. External Peripherals (Varpot & OLED)
        # -------------------------------------------------------------
        # Varpot: placed further left at X = -5.5
        # Tap height at Y = 3.5 aligns horizontally with WeAct PA0!
        pot = elm.Potentiometer().down(3).at((-5.5, 5.0)).label('Varpot\n(Speed)', loc='left')
        d += pot
        # Upper terminal to +3.3V
        d += elm.Line().up(0.6).at(pot.start)
        d += elm.Dot(open=True).label('+3.3V', loc='top')
        # Lower terminal to GND
        d += elm.Ground().at(pot.end)
        # Wiper (tap) to PA0 (weact.p7): direct straight horizontal line!
        d += elm.Line().to(weact.p7).at(pot.tap)

        # OLED Display connections at PA1 (SDA) and PA2 (SCL)
        d += elm.Line().left(2.2).at(weact.p8).label('OLED_SDA', loc='left')
        d += elm.Line().left(2.2).at(weact.p9).label('OLED_SCL', loc='left')

        d.save(svg_path)
        d.save(png_path)
    print("System schematic updated with extended FUT/CS drop lines and updated pin labels.")

if __name__ == '__main__':
    create_system_schematic()
