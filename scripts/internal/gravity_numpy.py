#!/usr/bin/env python3
"""用 numpy 直接从 URDF 递归计算各关节的重力矩 tau_g(q)。

不依赖 KDL：每一步都能用 TF 真值对账。
原理：关节 j 的力矩 = −Σ_{i∈子树(j)} [ (p_com_i − p_j) × (m_i·g) ] · a_j
"""
import math
import xml.etree.ElementTree as ET

import numpy as np

G = np.array([0.0, 0.0, -9.81])


def _rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy_to_R(rpy):
    r, p, y = rpy
    return _rot_z(y) @ _rot_y(p) @ _rot_x(r)


def axis_rot(axis, ang):
    a = np.array(axis, dtype=float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * (K @ K)


class UrdfModel:
    def __init__(self, path):
        root = ET.parse(path).getroot()
        self.links = {}
        for l in root.findall('link'):
            inert = l.find('inertial')
            if inert is None:
                self.links[l.get('name')] = (0.0, np.zeros(3))
                continue
            m = float(inert.find('mass').get('value'))
            io = inert.find('origin')
            com = np.array([float(x) for x in (io.get('xyz') if io is not None else '0 0 0').split()])
            self.links[l.get('name')] = (m, com)

        self.joints = {}
        self.children = {}
        for j in root.findall('joint'):
            name = j.get('name')
            parent = j.find('parent').get('link')
            child = j.find('child').get('link')
            o = j.find('origin')
            xyz = np.array([float(x) for x in (o.get('xyz') if o is not None else '0 0 0').split()])
            rpy = [float(x) for x in (o.get('rpy') if o is not None else '0 0 0').split()]
            ax = j.find('axis')
            axis = np.array([float(x) for x in (ax.get('xyz') if ax is not None else '0 0 1').split()])
            axis = axis / np.linalg.norm(axis)
            self.joints[name] = dict(parent=parent, child=child, xyz=xyz, R=rpy_to_R(rpy),
                                     axis=axis, type=j.get('type'))
            self.children.setdefault(parent, []).append(name)

    def fk(self, q, root_link='base_link'):
        """返回 {link: (R, t)}，q 为 {joint_name: angle}。"""
        out = {root_link: (np.eye(3), np.zeros(3))}

        def walk(link):
            for jn in self.children.get(link, []):
                j = self.joints[jn]
                Rp, tp = out[link]
                R_jf = Rp @ j['R']
                p_jf = tp + Rp @ j['xyz']
                if j['type'] == 'revolute':
                    Rc = R_jf @ axis_rot(j['axis'], float(q.get(jn, 0.0)))
                    tc = p_jf
                elif j['type'] == 'prismatic':
                    Rc = R_jf
                    tc = p_jf + R_jf @ (j['axis'] * float(q.get(jn, 0.0)))
                else:
                    Rc = R_jf
                    tc = p_jf
                out[j['child']] = (Rc, tc)
                walk(j['child'])

        walk(root_link)
        return out

    def tau_g(self, q):
        """返回 {joint_name: 重力矩}（N·m），符号为“维持不动所需施加的力矩”。"""
        poses = self.fk(q)
        result = {}
        for jn, j in self.joints.items():
            if j['type'] != 'revolute':
                continue
            Rp, tp = poses[j['parent']]
            R_jf = Rp @ j['R']
            p_j = tp + Rp @ j['xyz']
            a_w = R_jf @ j['axis']

            # 收集该关节子树内所有 link
            subtree, stack = [], [j['child']]
            while stack:
                cur = stack.pop()
                subtree.append(cur)
                for cj in self.children.get(cur, []):
                    stack.append(self.joints[cj]['child'])

            tau = 0.0
            for lname in subtree:
                m, com = self.links.get(lname, (0.0, np.zeros(3)))
                if m <= 0:
                    continue
                R_l, t_l = poses[lname]
                p_com = t_l + R_l @ com
                tau += np.dot(np.cross(p_com - p_j, m * G), a_w)
            result[jn] = -tau
        return result


if __name__ == '__main__':
    import sys
    m = UrdfModel(sys.argv[1] if len(sys.argv) > 1 else '/home/ty/DualArmRobot/tmp_gz/tbd6_ctrl_rviz.urdf')
    print('links:', len(m.links), 'joints:', len(m.joints))
    tg = m.tau_g({})
    for s in ('left', 'right'):
        print(s, [round(tg.get(f'{s}_j{i}', 0.0), 3) for i in range(1, 7)])
