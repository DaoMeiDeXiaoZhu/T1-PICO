"""Articulate the fixed T1 finger meshes in the Pico simulation."""

import xml.etree.ElementTree as ET

import numpy as np


# G1-style axes and left-hand limits. Mirroring reverses the Z joints;
# the thumb base rotates about Y, so it keeps the same sign on both sides.
FINGERS = (
    ('thumb_0', '0 1 0', -1.0472, 1.0472, -.35, 2.45),
    ('thumb_1', '0 0 1', -.724312, 1.0472, .65, .7),
    ('thumb_2', '0 0 1', 0., 2.0944, .70, .7),
    ('index_0', '0 0 1', -1.8326, .191986, -1., .7),
    ('index_1', '0 0 1', -2.0944, 0., -1.4, .7),
    ('middle_0', '0 0 1', -1.8326, .191986, -1., .7),
    ('middle_1', '0 0 1', -2.0944, 0., -1.4, .7),
)


def add_finger_actuators(xml):
    actuator = xml.find('actuator')
    names, closed = [], []
    for side in ('left', 'right'):
        hand_names, hand_closed = [], []
        for finger, axis, lower, upper, flexion, effort in FINGERS:
            stem = f'{side}_hand_{finger}'
            body = xml.find(f".//body[@name='{stem}_link']")
            if body is None:
                raise ValueError(f'Missing T1 finger body {stem}_link')
            if side == 'right' and finger != 'thumb_0':
                lower, upper, flexion = -upper, -lower, -flexion
            ET.SubElement(body, 'joint', name=f'{stem}_joint', type='hinge', axis=axis,
                          range=f'{lower} {upper}', limited='true', armature='.001')
            # These fixed-hand meshes have no calibrated fingertip contacts.
            for geom in body.findall('geom'):
                geom.set('contype', '0')
                geom.set('conaffinity', '0')
            ET.SubElement(actuator, 'position', name=stem, joint=f'{stem}_joint',
                          kp='2.5', kv='.12', forcelimited='true', forcerange=f'{-effort} {effort}')
            hand_names.append(stem)
            hand_closed.append(flexion)
        names.append(hand_names)
        closed.append(hand_closed)
    return names, np.asarray(closed)
