"""Breakout terminal rails on the crane MCU carrier (Group 13, 22 Nov 2026).

A1 = 24-way terminal rail, B1 = 8-way terminal rail. Each terminal is soldered to
the MCU header pin in column 2. This is the single list used by the test tools;
the same table is printed in every integration test document.
"""

# (breakout, header pin, signal, description, package)
BREAKOUT = [
    ("A1.1", "J6.1", "LC_EXC+", "Load cell 3.3 V excitation (RED)", "MCTR 2"),
    ("A1.2", "J6.2", "LC_EXC-", "Load cell GND (BLACK)", "MCTR 2"),
    ("A1.3", "J6.5", "LC_SIG+", "Load cell signal + (GREEN), ADS1220 AIN0", "MCTR 2"),
    ("A1.4", "J6.6", "LC_SIG-", "Load cell signal - (WHITE), ADS1220 AIN1", "MCTR 2"),
    ("A1.5", "J4.8", "HOIST_BRAKE", "Brake logic + (MCP GPB5), HIGH = applied", "MCTR 2"),
    ("A1.6", "J4.12", "GND", "Brake logic GND", "MCTR 2"),
    ("A1.7", "J4.1", "GND", "HW-095 logic GND (motor PSU GND joined here)", "MCTR 1"),
    ("A1.8", "J7.4", "LAT_PWM_ENB", "Motor B PWM -> HW-095 ENB (GPIO42, 5 kHz)", "MCTR 1"),
    ("A1.9", "J4.4", "MOT_IN1", "Motor direction 1 (MCP GPB1)", "MCTR 1"),
    ("A1.10", "J4.5", "MOT_IN2", "Motor direction 2 (MCP GPB2)", "MCTR 1"),
    ("A1.11", "J7.9", "LAT_PWM_ENA", "Motor A PWM -> HW-095 ENA (GPIO18, 5 kHz)", "MCTR 1"),
    ("A1.12", "J7.12", "ENC_A", "Wheel encoder A (GPIO21, PCNT), <= 3.3 V", "MCTR 1"),
    ("A1.13", "J7.8", "VFD_SPWM_A", "SPWM phase A, 10 kHz (GPIO38)", "EEII 1"),
    ("A1.14", "J7.7", "VFD_SPWM_B", "SPWM phase B, 10 kHz (GPIO39)", "EEII 1"),
    ("A1.15", "J7.6", "VFD_SPWM_C", "SPWM phase C, 10 kHz (GPIO40)", "EEII 1"),
    ("A1.16", "J3.4", "DRV_EN", "Drive enable, HIGH = off (MCP GPA1) - not driven in v5.3.0", "EEII 1"),
    ("A1.17", "J6.7", "VFD_CURR_IN", "Drive current sensor (ACS712 via divider), AIN2", "EEII 1"),
    ("A1.18", "J6.4", "GNDREF", "Drive current sensor analog GND", "EEII 1"),
    ("A1.19", "J3.12", "GND", "Drive logic GND", "EEII 1"),
    ("A1.20", "J3.12", "GND", "Magnet logic GND", "EEII 2"),
    ("A1.21", "J3.6", "MAG_LOGIC", "Magnet logic enable (MCP GPA3), HIGH = engaging", "EEII 2"),
    ("A1.22", "J7.5", "MAG_PWM", "Magnet PWM 15 kHz, 99 % on / 10 % release (GPIO41)", "EEII 2"),
    ("A1.23", "J6.8", "MAG_CURR_IN", "Coil current sensor, AIN3", "EEII 2"),
    ("A1.24", "J6.9", "GNDREF", "Coil current sensor analog GND", "EEII 2"),
    ("B1.1", "J3.12", "GND", "Status light driver GND (24 V PSU 0 V joined here)", "REII"),
    ("B1.2", "J3.9", "LIGHT_GREEN", "Status light green (MCP GPA6) via driver", "REII"),
    ("B1.3", "J3.8", "LIGHT_AMBER", "Status light amber (MCP GPA5) via driver", "REII"),
    ("B1.4", "J3.7", "LIGHT_RED", "Status light red (MCP GPA4) via driver", "REII"),
    ("B1.5", "J3.12", "GND", "E-stop NO contact, side 2", "REII"),
    ("B1.6", "J7.10", "ESTOP_IN", "E-stop NO contact, side 1 (GPIO10, pull-up, pressed = LOW)", "REII"),
    ("B1.7", "J3.3", "NRF_CE", "nRF24L01+ CE (MCP GPA0)", "REII"),
    ("B1.8", "J7.11", "ENC_B", "Wheel encoder B (GPIO4, PCNT), <= 3.3 V", "MCTR 1"),
]

HEADER_TO_BREAKOUT: dict[str, list[str]] = {}
for _b, _h, *_ in BREAKOUT:
    HEADER_TO_BREAKOUT.setdefault(_h, []).append(_b)


def label(header_pins: str) -> str:
    """'J4.4/J4.5 (+J4.6/J4.7)' -> 'J4.4=A1.9/J4.5=A1.10 (+J4.6=n.c./J4.7=n.c.)'."""
    import re

    def sub(m: "re.Match[str]") -> str:
        pin = m.group(0)
        b = HEADER_TO_BREAKOUT.get(pin)
        return f"{pin}={'+'.join(b)}" if b else f"{pin}=n.c."

    return re.sub(r"J\d+\.\d+", sub, header_pins)
