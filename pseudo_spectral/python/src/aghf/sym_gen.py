import numpy as np
import ipdb

def NM_2p_cm(x1, x2, x3, x4, xd1, xd2, xd3, xd4, xdd1, xdd2, xdd3, xdd4, k_sym1, arr_cont):
    """
    This function can be improved: the output always has the same shape.
    Thus, as an output pass a reference to the array were the output will be stored
    and just store the result there instead of reallocating memory everytime.

    arr_cont: (N + 1) x ( 2 * NB )
    """
    t2 = np.cos(x1)
    t3 = np.cos(x2)
    t4 = np.sin(x1)
    t5 = np.sin(x2)
    t6 = x1 + x2
    t7 = x3 + x4
    t8 = xd1 + xd2
    t9 = xd3 + xd4
    t10 = x3 * 2.0
    t11 = x4 * 2.0
    t12 = x3 ** 2
    t13 = xd1 * 2.0
    t14 = xd2 * 2.0
    t22 = -xdd4
    t15 = t3 * 2.0
    t16 = t3 ** 2
    t18 = np.cos(t6)
    t19 = np.sin(t6)
    t20 = -t13
    t21 = -t14
    t23 = t3 * 1.8e+1
    t24 = t3 * 5.2e+1
    t25 = t5 * x3 * xd3
    t26 = t3 / 2.0
    t27 = t3 + 3.0 / 2.0
    t32 = t3 / 8.0
    t37 = (t5 * x3) / 2.0
    t38 = (t5 * x4) / 2.0
    t46 = (t5 * xd2) / 8.0
    t47 = (t5 * t12) / 2.0
    t48 = t5 * x3 * x4 * (-1.0 / 2.0)
    t49 = (t5 * t7) / 2.0
    t59 = t5 * t7 * x4 * (-1.0 / 2.0)
    t60 = t2 * 1.4715e+1
    t66 = t4 * xd1 * 1.4715e+1
    t17 = t16 ** 2
    t28 = t15 + 1.0
    t30 = t3 * t15
    t31 = t16 * 4.0
    t33 = t16 * 8.0
    t35 = t16 * 2.0e+1
    t36 = t16 * 4.0e+1
    t39 = t10 + t20
    t40 = t11 + t21
    t41 = t37 * x4
    t42 = t37 * xd4
    t43 = t38 * xd3
    t45 = t27 ** 2
    t50 = t26 * x3 * x4 * xd2
    t52 = t7 * t38
    t53 = t49 * xd4
    t54 = t9 * t38
    t55 = t12 * t26 * xd2
    t56 = t26 + 1.0 / 4.0
    t61 = t7 * t26 * x4 * xd2
    t62 = t5 * t14 * t27
    t68 = t18 * (9.81e+2 / 2.0e+2)
    t69 = (t5 * t27 * xd2) / 2.0
    t73 = t8 * t19 * (9.81e+2 / 2.0e+2)
    t84 = t37 + t38 + t49
    t29 = t28 + 2.0
    t34 = t17 * 1.6e+1
    t44 = -t36
    t51 = t31 - 5.0
    t57 = k_sym1 * t39
    t58 = k_sym1 * t40
    t63 = t28 + t30
    t67 = t56 ** 2
    t70 = t23 + t33 + 7.0
    t71 = t5 * t56 * xd2
    t72 = t24 + t35 + 3.7e+1
    t75 = t27 * t56
    t77 = -t73
    t81 = t47 + t68
    t98 = t48 + t59 + t60 + t68
    t124 = t42 + t43 + t50 + t53 + t54 + t61 + t66 + t73
    t64 = 1.0 / t51
    t76 = t67 + 1.0 / 1.6e+1
    t78 = t34 + t44 + 2.5e+1
    t80 = t45 + t67
    t86 = t62 + t71
    t87 = t32 + t75 + 1.0 / 1.6e+1
    t88 = t25 + t55 + t77
    t89 = t46 + t69 + t71
    t65 = t64 ** 2
    t74 = t5 * t64 * x4 * 4.0
    t79 = 1.0 / t78
    t82 = t5 * t28 * t64 * x3 * 4.0
    t85 = t5 * t29 * t64 * x3 * 8.0
    t91 = t5 * t64 * t81 * xd2 * 8.0
    t92 = t5 * t64 * t81 * xd2 * 1.6e+1
    t95 = t28 * t64 * t81 * 4.0
    t96 = t29 * t64 * t81 * 8.0
    t102 = t28 * t64 * t88 * 4.0
    t103 = t29 * t64 * t88 * 8.0
    t104 = t64 * t80 * t84 * 4.0
    t105 = t64 * t98 * 4.0
    t107 = t28 * t64 * t76 * t84 * 4.0
    t109 = t5 * t64 * t98 * xd2 * 8.0
    t115 = t64 * t84 * t87 * 4.0
    t121 = t28 * t64 * t84 * t87 * -4.0
    t125 = t64 * t124 * 4.0
    t83 = t28 * t74
    t90 = t74 + t82
    t93 = -t91
    t94 = -t92
    t97 = -t96
    t100 = t3 * t5 * t28 * t65 * t81 * xd2 * 3.2e+1
    t101 = t3 * t5 * t29 * t65 * t81 * xd2 * 6.4e+1
    t106 = -t105
    t108 = -t107
    t111 = t28 * t105
    t112 = t3 * t5 * t65 * t98 * xd2 * 3.2e+1
    t119 = t3 * t5 * t28 * t65 * t98 * xd2 * -3.2e+1
    t120 = t28 * t115
    t127 = t28 * t125
    t134 = t104 + t121
    t99 = t83 + t85
    t110 = t80 * t90
    t114 = -t112
    t117 = t87 * t90
    t118 = t28 * t112
    t126 = t95 + t106 + xd3
    t128 = t97 + t111 + xd4
    t131 = t108 + t115
    t158 = t22 + t94 + t101 + t103 + t109 + t119 + t127
    t113 = t76 * t99
    t122 = t87 * t99
    t129 = t5 * t14 * t56 * t128
    t130 = t80 * t126
    t132 = t76 * t128
    t133 = t86 * t126 * 2.0
    t135 = t87 * t126
    t137 = t87 * t128
    t138 = t89 * t126 * 2.0
    t140 = t89 * t128 * 2.0
    t141 = t126 * t134
    t142 = -t128 * (t107 - t115)
    t149 = t93 + t100 + t102 + t114 + t125 + xdd3
    t159 = t76 * t158 * 2.0
    t160 = t87 * t158 * 2.0
    t116 = -t113
    t123 = -t122
    t144 = -t128 * (t113 - t117)
    t145 = t132 + t135
    t146 = t130 + t137
    t154 = t80 * t149 * 2.0
    t156 = t87 * t149 * 2.0
    t136 = t116 + t117
    t139 = t110 + t123
    t147 = t64 * t84 * t146 * 4.0
    t148 = t28 * t64 * t84 * t145 * 4.0
    t151 = t90 * t146
    t152 = t99 * t145
    t155 = -t154
    t157 = -t156
    t143 = t126 * t139
    t150 = -t148
    t153 = -t152
    t161 = t129 + t138 + t157 + t159
    t162 = t133 + t140 + t155 + t160
    t163 = t58 + t141 + t142 + t147 + t150
    t164 = t57 + t143 + t144 + t151 + t153
    # NM_expr = [xd3 * -2.0 + xdd1 * 2.0, 
    #            xd4 * -2.0 + xdd2 * 2.0, 
    #            t63 * t79 * t162 * -3.2e+1 - t63 * t79 * t164 * 3.2e+1 + t70 * t79 * t161 * 1.6e+1 + t70 * t79 * t163 * 1.6e+1,
    #            t70 * t79 * t162 * 1.6e+1 - t72 * t79 * t161 * 1.6e+1 + t70 * t79 * t164 * 1.6e+1 - t72 * t79 * t163 * 1.6e+1]
    p1 = xd3 * -2.0 + xdd1 * 2.0
    p2 = xd4 * -2.0 + xdd2 * 2.0
    p3 = t63 * t79 * t162 * -3.2e+1 - t63 * t79 * t164 * 3.2e+1 + t70 * t79 * t161 * 1.6e+1 + t70 * t79 * t163 * 1.6e+1
    p4 = t70 * t79 * t162 * 1.6e+1 - t72 * t79 * t161 * 1.6e+1 + t70 * t79 * t164 * 1.6e+1 - t72 * t79 * t163 * 1.6e+1
    arr_cont[:, 0] = p1
    arr_cont[:, 1] = p2
    arr_cont[:, 2] = p3
    arr_cont[:, 3] = p4
    # ipdb.set_trace()

def L_2p(x1, x2, x3, x4, xd1, xd2, xd3, xd4, k1):
    t2 = np.cos(x1)
    t3 = np.cos(x2)
    t4 = np.sin(x2)
    t5 = x1 + x2
    t6 = x3**2
    t7 = x4**2
    t8 = t3**2
    t9 = np.cos(t5)
    t11 = t2 * 2.943e+3
    t12 = t4 * x3 * x4 * 2.0e+2
    t14 = t4 * t7 * 1.0e+2
    t10 = t8 * 4.0
    t13 = -t11
    t16 = t3 * t9 * 1.962e+3
    t15 = t10 - 5.0
    t17 = 1.0 / t15
    L = (xd3 + (t17 * (t12 + t13 + t14 + t16 + t4 * t6 * 1.0e+2 + t3 * t4 * t6 * 2.0e+2)) / 5.0e+1)**2 + \
        (xd4 - (t17 * (t9 * 4.905e+3 + t12 + t13 + t14 + t16 - t2 * t3 * 5.886e+3 + t4 * t6 * 6.0e+2 + 
                      t3 * t4 * t6 * 4.0e+2 + t3 * t4 * t7 * 2.0e+2 + t3 * t4 * x3 * x4 * 4.0e+2)) / 5.0e+1)**2 + \
        k1 * (x3 - xd1)**2 + k1 * (x4 - xd2)**2
    
    return L