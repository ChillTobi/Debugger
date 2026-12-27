"""Writes FtdiDebugger.kicad_sym: TXU0101 / TXU0104 / TXU0204 / TXU0304 translators, TPS2553 fuse, ADS8661W, power symbols VTG and +5VA.

TXU0101 (TI SCES940A): 1 VCCA, 2 GND, 3 A (input, VCCA), 4 B (3-state output, VCCB), 5 OE (active high,
referenced to VCCA or VCCB, weak pull-down), 6 VCCB.  1.1 ... 5.5 V on both sides; outputs high-Z when a
supply is below 100 mV.  Symbol: OE and GND at the bottom so that the cells of the schematic stay compact.
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def font(hide=False, justify=None):
    out = '(effects (font (size 1.27 1.27))%s%s)' % (' (justify %s)' % justify if justify else '',
                                                    ' (hide yes)' if hide else '')
    return out


def prop(name, value, x=0.0, y=0.0, hide=False, justify=None):
    return ('\t\t(property "%s" "%s" (at %g %g 0) (show_name no) (do_not_autoplace no) %s)\n'
            % (name, value, x, y, font(hide, justify)))


def pin(kind, x, y, angle, length, name, number):
    return ('\t\t\t(pin %s line (at %g %g %d) (length %g) (name "%s" %s) (number "%s" %s))\n'
            % (kind, x, y, angle, length, name, font(), number, font()))


def line(*pts):
    xy = ' '.join('(xy %g %g)' % p for p in pts)
    return '\t\t\t(polyline (pts %s) (stroke (width 0.254) (type default)) (fill (type none)))\n' % xy


def txu0101():
    s = '\t(symbol "TXU0101"\n'
    s += '\t\t(exclude_from_sim no) (in_bom yes) (on_board yes) (in_pos_files yes)' \
         ' (duplicate_pin_numbers_are_jumpers no)\n'
    s += prop('Reference', 'U', -6.35, 8.89)
    s += prop('Value', 'TXU0101DBV', 3.81, 8.89, justify='left')
    s += prop('Footprint', 'Package_TO_SOT_SMD:SOT-23-6', 0, -12.7, hide=True)
    s += prop('Datasheet', 'https://www.ti.com/lit/ds/symlink/txu0101.pdf', 0, -15.24, hide=True)
    s += prop('Description', 'Single-bit fixed-direction level translator A -> B, 1.1...5.5 V, Schmitt inputs, '
              '3-state output (OE high = enabled), SOT-23-6', hide=True)
    s += prop('ki_keywords', 'level shifter translator', hide=True)
    s += prop('ki_fp_filters', 'SOT?23*', hide=True)
    s += '\t\t(symbol "TXU0101_0_1"\n'
    s += ('\t\t\t(rectangle (start -7.62 7.62) (end 7.62 -7.62) (stroke (width 0.254) (type default))'
          ' (fill (type background)))\n')
    s += line((-2.54, 2.54), (2.54, 0), (-2.54, -2.54), (-2.54, 2.54))
    s += line((-5.08, 0), (-2.54, 0))
    s += line((2.54, 0), (5.08, 0))
    s += line((-2.54, -5.08), (-2.54, -1.27))       # OE into the buffer
    s += '\t\t)\n'
    s += '\t\t(symbol "TXU0101_1_1"\n'
    s += pin('power_in', -2.54, 10.16, 270, 2.54, 'VCCA', '1')
    s += pin('power_in', 2.54, -10.16, 90, 2.54, 'GND', '2')
    s += pin('input', -10.16, 0, 0, 2.54, 'A', '3')
    s += pin('tri_state', 10.16, 0, 180, 2.54, 'B', '4')
    s += pin('input', -2.54, -10.16, 90, 2.54, 'OE', '5')
    s += pin('power_in', 2.54, 10.16, 270, 2.54, 'VCCB', '6')
    s += '\t\t)\n\t\t(embedded_fonts no)\n\t)\n'
    return s


def tps2553():
    """TI TPS2553DBV (SLVS841G): 1 IN, 2 GND, 3 EN (active high), 4 FAULT# (open drain), 5 ILIM, 6 OUT."""
    s = '\t(symbol "TPS2553DBV"\n'
    s += '\t\t(exclude_from_sim no) (in_bom yes) (on_board yes) (in_pos_files yes)' \
         ' (duplicate_pin_numbers_are_jumpers no)\n'
    s += prop('Reference', 'U', -7.62, 6.35, justify='left')
    s += prop('Value', 'TPS2553DBV', 0, 6.35, justify='left')
    s += prop('Footprint', 'Package_TO_SOT_SMD:SOT-23-6', 0, -15.24, hide=True)
    s += prop('Datasheet', 'https://www.ti.com/lit/ds/symlink/tps2553.pdf', 0, -17.78, hide=True)
    s += prop('Description', 'Adjustable current-limited power switch (electronic fuse) 2.5...6.5 V, 75 mA...1.7 A, '
              'auto retry, reverse-voltage protection, EN active high, SOT-23-6', hide=True)
    s += prop('ki_keywords', 'efuse current limit power switch', hide=True)
    s += prop('ki_fp_filters', 'SOT?23*', hide=True)
    s += '\t\t(symbol "TPS2553DBV_0_1"\n'
    s += ('\t\t\t(rectangle (start -7.62 5.08) (end 7.62 -7.62) (stroke (width 0.254) (type default))'
          ' (fill (type background)))\n')
    s += '\t\t)\n\t\t(symbol "TPS2553DBV_1_1"\n'
    s += pin('power_in', -10.16, 2.54, 0, 2.54, 'IN', '1')
    s += pin('power_in', 0, -10.16, 90, 2.54, 'GND', '2')
    s += pin('input', -10.16, -2.54, 0, 2.54, 'EN', '3')
    s += pin('open_collector', 10.16, -2.54, 180, 2.54, '~{FAULT}', '4')
    s += pin('passive', 5.08, -10.16, 90, 2.54, 'ILIM', '5')
    s += pin('power_out', 10.16, 2.54, 180, 2.54, 'OUT', '6')
    s += '\t\t)\n\t\t(embedded_fonts no)\n\t)\n'
    return s


def txu0104(n_ab=4):
    """TI TXU0104PW (SCES937B), TXU0304PW (SCES935A), TXU0204PW (SCES936A); same frame:
    1 VCCA, 2-5 A1-A4 (VCCA), 6 NC, 7 GND, 8 OE (active high, VCCA or VCCB level), 9 NC, 13-10 B1-B4 (VCCB),
    14 VCCB.  Channels 1..n_ab go A -> B (A input, B 3-state output), the rest B -> A (B input, A output):
    TXU0104 4 + 0, TXU0304 3 + 1, TXU0204 2 + 2.  Inputs have static pull-downs."""
    name = {4: 'TXU0104PW', 3: 'TXU0304PW', 2: 'TXU0204PW'}[n_ab]
    split = {4: 'A -> B', 3: '3 x A -> B, 1 x B -> A', 2: '2 x A -> B, 2 x B -> A'}[n_ab]
    s = '\t(symbol "%s"\n' % name
    s += '\t\t(exclude_from_sim no) (in_bom yes) (on_board yes) (in_pos_files yes)' \
         ' (duplicate_pin_numbers_are_jumpers no)\n'
    s += prop('Reference', 'U', -7.62, 8.89, justify='left')
    s += prop('Value', name, 3.81, 8.89, justify='left')
    s += prop('Footprint', 'Package_SO:TSSOP-14_4.4x5mm_P0.65mm', 0, -17.78, hide=True)
    s += prop('Datasheet', 'https://www.ti.com/lit/ds/symlink/%s.pdf' % name[:7].lower(), 0, -20.32, hide=True)
    s += prop('Description', '4-bit fixed-direction level translator %s, 1.1...5.5 V, Schmitt inputs, '
              '3-state outputs (OE high = enabled), TSSOP-14' % split, hide=True)
    s += prop('ki_keywords', 'level shifter translator', hide=True)
    s += prop('ki_fp_filters', 'TSSOP*4.4x5mm*P0.65mm*', hide=True)
    s += '\t\t(symbol "%s_0_1"\n' % name
    s += ('\t\t\t(rectangle (start -7.62 7.62) (end 7.62 -12.7) (stroke (width 0.254) (type default))'
          ' (fill (type background)))\n')
    s += '\t\t)\n\t\t(symbol "%s_1_1"\n' % name
    s += pin('power_in', -2.54, 10.16, 270, 2.54, 'VCCA', '1')
    for k in range(4):
        if k < n_ab:
            s += pin('input', -10.16, 5.08 - 2.54 * k, 0, 2.54, 'A%d' % (k + 1), str(2 + k))
            s += pin('tri_state', 10.16, 5.08 - 2.54 * k, 180, 2.54,
                     ('B%d' if n_ab == 4 else 'B%dY') % (k + 1), str(13 - k))
        else:
            s += pin('tri_state', -10.16, 5.08 - 2.54 * k, 0, 2.54, 'A%dY' % (k + 1), str(2 + k))
            s += pin('input', 10.16, 5.08 - 2.54 * k, 180, 2.54, 'B%d' % (k + 1), str(13 - k))
    s += pin('no_connect', -5.08, -15.24, 90, 2.54, 'NC', '6')
    s += pin('power_in', 0, -15.24, 90, 2.54, 'GND', '7')
    s += pin('input', -10.16, -7.62, 0, 2.54, 'OE', '8')
    s += pin('no_connect', 5.08, -15.24, 90, 2.54, 'NC', '9')
    s += pin('power_in', 2.54, 10.16, 270, 2.54, 'VCCB', '14')
    s += '\t\t)\n\t\t(embedded_fonts no)\n\t)\n'
    return s


def power(name, description):
    s = '\t(symbol "%s"\n\t\t(power global)\n\t\t(pin_numbers (hide yes))\n\t\t(pin_names (offset 0) (hide yes))\n' % name
    s += '\t\t(exclude_from_sim no) (in_bom yes) (on_board yes) (in_pos_files yes)' \
         ' (duplicate_pin_numbers_are_jumpers no)\n'
    s += prop('Reference', '#PWR', 0, -3.81, hide=True)
    s += prop('Value', name, 0, 3.556)
    s += prop('Footprint', '', hide=True)
    s += prop('Datasheet', '', hide=True)
    s += prop('Description', description, hide=True)
    s += prop('ki_keywords', 'global power', hide=True)
    s += '\t\t(symbol "%s_0_1"\n' % name
    s += line((-0.762, 1.27), (0, 2.54), (0.762, 1.27))
    s += line((0, 0), (0, 2.54))
    s += '\t\t)\n\t\t(symbol "%s_1_1"\n' % name
    s += pin('power_in', 0, 0, 90, 0, '', '1')
    s += '\t\t)\n\t\t(embedded_fonts no)\n\t)\n'
    return s


def vtg():
    return power('VTG', 'Target voltage 1.65 ... 5.5 V (power symbol, global label VTG)')


def ads8661w():
    """Copied from PowerControl.kicad_sym (pinout checked 2026-12-06 against TI SBASB35, RUM WQFN-16)."""
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ads8661w.kicad_sym_part'),
              encoding='utf-8') as h:
        return h.read()


def write():
    text = ('(kicad_symbol_lib\n\t(version 20251024)\n\t(generator "ftdidebugger_gen_library")\n'
            '\t(generator_version "10.0")\n' + txu0101() + txu0104() + txu0104(3) + txu0104(2) + tps2553() + ads8661w() + vtg()
            + power('+5VA', 'ADC analog supply, +5V behind a ferrite (power symbol, global label +5VA)') + ')\n')
    with open(os.path.join(ROOT, 'FtdiDebugger.kicad_sym'), 'w', encoding='utf-8', newline='\n') as h:
        h.write(text)


if __name__ == '__main__':
    write()
    print('FtdiDebugger.kicad_sym written')
