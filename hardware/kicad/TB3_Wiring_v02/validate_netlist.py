#!/usr/bin/env python3
"""Check the exported assembly netlist; this is not ERC or hardware validation."""
import argparse
import csv
from pathlib import Path
from xml.etree import ElementTree as ET


def load(path):
    root = ET.parse(path).getroot()
    groups = {}
    names = {}
    for net in root.findall('./nets/net'):
        pins = frozenset((n.attrib['ref'], n.attrib['pin']) for n in net.findall('node'))
        for pin in pins:
            if pin in groups:
                raise ValueError(f'Duplicate pin in netlist: {pin}')
            groups[pin] = pins
            names[pin] = net.attrib['name']
    return root, groups, names


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('netlist', type=Path)
    parser.add_argument('--baseline', type=Path, help='Optional v0.1 XML netlist')
    parser.add_argument('--csv', type=Path, help='Write pin/net index from this export')
    args = parser.parse_args()
    root, groups, names = load(args.netlist)
    checks = 0

    def connected(*pins):
        nonlocal checks
        pins = tuple(tuple(p) for p in pins)
        if not set(pins) <= groups.get(pins[0], frozenset()):
            raise ValueError(f'Missing connection: {pins}')
        checks += 1

    def isolated(pin):
        nonlocal checks
        pin = tuple(pin)
        if groups.get(pin) != frozenset([pin]) or not names[pin].startswith('unconnected-'):
            raise ValueError(f'Expected unused pin: {pin}')
        checks += 1

    # Protected battery chain and independent OpenCR / Pi branches.
    connected(('BT1', '+'), ('F1', '1'))
    connected(('F1', '2'), ('SW1', '1'))
    connected(('SW1', '2'), ('U5', 'IN+'))
    connected(('U5', 'OUT+'), ('F2', '1'), ('F4', '1'))
    connected(('F2', '2'), ('U1', 'J14.2'))
    connected(('F4', '2'), ('U6', 'IN+'))
    connected(('BT1', '-'), ('U5', 'IN-'), ('U5', 'OUT-'), ('U6', 'IN-'), ('U1', 'J14.1'))
    for module_pin, pi_pin in [('VBUS', 'C.A4/A9/B4/B9'), ('GND', 'C.A1/A12/B1/B12'), ('CC1', 'C.A5'), ('CC2', 'C.B5')]:
        connected(('U6', module_pin), ('U3', pi_pin))
    for pin in ('1', '2', '3'):
        connected(('M1', pin), ('M2', pin), ('U1', f'J15.{pin}'), ('U1', f'J16.{pin}'))
    for pin in range(1, 5):
        connected(('U3', f'USB2A.{pin}'), ('U1', f'J11.{5 if pin == 4 else pin}'))
        connected(('U3', f'USB3B.{pin}'), ('U9', f'USB_A.{pin}'))
        connected(('U3', f'FAN.{pin}'), ('U8', f'FAN.{pin}'))
        isolated(('U3', f'USB2B.{pin}'))
    camera = ['C.A4/A9/B4/B9', 'C.A7/B7', 'C.A6/B6', 'C.A1/A12/B1/B12', 'C.TX-', 'C.TX+', 'C.SHIELD', 'C.RX-', 'C.RX+']
    for pin, device_pin in enumerate(camera, 1):
        connected(('U3', f'USB3A.{pin}'), ('U7', device_pin))
    for pin in range(1, 17):
        connected(('U3', f'PCIE.{pin}'), ('U4', f'FFC.{pin}'))
    for pin in range(1, 41):
        connected(('U3', f'GPIO.{pin}'), ('U4', f'GPIO.{pin}'))

    connected(('U10', 'VIN'), ('U3', 'GPIO.1'), ('R1', '1'))
    connected(('U10', 'GND'), ('U3', 'GPIO.9'), ('SW2', 'COM'))
    connected(('U10', 'SDA'), ('U3', 'GPIO.3'))
    connected(('U10', 'SCL'), ('U3', 'GPIO.5'))
    connected(('SW2', 'NO'), ('U3', 'GPIO.11'), ('R1', '2'))
    for pin in [('U10', 'XSHUT'), ('U10', 'INT'), ('SW2', 'NC'), ('U1', 'J11.4')]:
        isolated(pin)
    rails = [('BT1', '+'), ('U5', 'OUT+'), ('U6', 'VBUS'), ('U3', 'GPIO.2'), ('U3', 'GPIO.1'), ('U10', 'SDA'), ('U10', 'SCL'), ('SW2', 'NO'), ('SW2', 'COM')]
    if len({groups[p] for p in rails}) != len(rails):
        raise ValueError('Battery, supply, ground or signal nets are unexpectedly shorted')
    checks += 1
    refs = {c.attrib['ref'] for c in root.findall('./components/comp')}
    hat = next(c for c in root.findall('./components/comp') if c.attrib['ref'] == 'U4')
    if hat.findtext('value') != 'AI HAT+ 26 TOPS / Hailo-8':
        raise ValueError('AI HAT must match the confirmed 26 TOPS purchase model')
    checks += 1
    if refs & {'U2', 'M3', 'F3'}:
        raise ValueError('Unselected gripper components are still present')
    checks += 1
    if len(root.findall('./design/sheet')) != 5:
        raise ValueError('Expected all five schematic sheets')
    checks += 1

    if args.baseline:
        _, old_groups, _ = load(args.baseline)
        retained = set(old_groups) & set(groups)
        # USB2B was deliberately disconnected from the removed actuator interface.
        retained -= {('U3', f'USB2B.{n}') for n in range(1, 5)}
        for pin in retained:
            if old_groups[pin] & retained != groups[pin] & retained:
                raise ValueError(f'Existing connection changed: {pin}')
        print(f'PASS: baseline connectivity preserved for {len(retained)} retained pins')
    if args.csv:
        with args.csv.open('w', encoding='utf-8-sig', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['reference', 'physical_contact_or_functional_terminal', 'net_name'])
            writer.writerows((ref, pin, names[(ref, pin)]) for ref, pin in sorted(groups))
    print(f'PASS: {checks} wiring checks; 5 sheets; {len(refs)} components; {len(groups)} pins')


if __name__ == '__main__':
    main()
