"""Yeni duvarlarin eldeki haritaya gore kaymasini bulur (yanlis RTK Fixed 1 m+ kaydirabiliyor). ROS kullanmaz."""
import cv2
import numpy as np

ARA = 25                # hucre: +-2.5 m aranir
EN_AZ = 60              # bu kadar ortak duvar hucresi olmadan karar verilmez


def kayma(taban, bakilan, yeni, h=0.1):
    """taban, bakilan: bool izgara (duvar / daha once gorulen); yeni: (n, 2) satir,sutun duvar hucreleri.
    (d_satir, d_sutun, once, sonra, n): yeni hucrelere EKLENECEK kayma; once/sonra: 20 cm icinde eslesme orani.
    Karar verilemiyorsa None."""
    if len(yeni) < EN_AZ:
        return None
    n = np.asarray(yeni, np.int32)
    a = np.maximum(n.min(0) - ARA - 12, 0)
    b = np.minimum(n.max(0) + ARA + 13, taban.shape)
    T, B = taban[a[0]:b[0], a[1]:b[1]].astype(np.uint8), bakilan[a[0]:b[0], a[1]:b[1]]
    n = n - a
    n = n[((n >= ARA) & (n < np.array(T.shape) - ARA)).all(1)]
    if len(n) < EN_AZ or T.sum() < EN_AZ:
        return None
    puan = np.exp(-(cv2.distanceTransform(1 - T, cv2.DIST_L2, 5) * h / 0.15) ** 2).astype(np.float32)
    G = np.zeros(((2 * ARA + 1),) * 2)
    O = np.zeros_like(G)
    for i in range(-ARA, ARA + 1):
        for j in range(-ARA, ARA + 1):
            r, c = n[:, 0] + i, n[:, 1] + j
            g = B[r, c]
            O[i + ARA, j + ARA] = g.sum()
            G[i + ARA, j + ARA] = puan[r, c].sum()
    n0 = max(O[ARA, ARA], 1.0)
    P = G / np.maximum(O, max(EN_AZ, 0.5 * n0))         # az ortak alanla yuksek oran sayilmasin
    if O.max() < EN_AZ:
        return None
    i, j = np.unravel_index(P.argmax(), P.shape)
    uzak = np.hypot(*np.meshgrid(np.arange(2 * ARA + 1) - i, np.arange(2 * ARA + 1) - j, indexing='ij')) > 5
    return int(i - ARA), int(j - ARA), float(P[ARA, ARA]), float(P[i, j]), int(O[i, j]), float(P[uzak].max())
