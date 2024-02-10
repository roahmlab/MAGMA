from ps_aghf.cheb import Cheb
import numpy as np


def main():
    p = 3
    N = 2
    X0 = np.zeros(shape=(2*N, 1)).astype(np.double, order='F')
    X0[0] = - np.pi / 2
    Xf = np.zeros(shape=(2*N, 1)).astype(np.double, order='F')
    Xf[0] = np.pi / 2
    cheb = Cheb(p, N, X0, Xf)

if __name__ == "__main__":
    main()