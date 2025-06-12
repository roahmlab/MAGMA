import numpy as np
from paper_scripts.plotting_utils.custom_legend import HandlerTitle
import os

curr_dir = os.path.dirname(__file__)

one_link_solve_times = [0.0080000000000000001665,
                        0.0070000000000000001457,
                        0.0070000000000000001457,
                        0.0070000000000000001457,
                        0.0070000000000000001457,
                        0.0070000000000000001457,
                        0.0070000000000000001457,
                        0.0070000000000000001457,
                        0.0070000000000000001457,
                        0.0070000000000000001457]

two_link_solve_times = [0.010000000000000000208,
                        0.00899999999999999932,
                        0.00899999999999999932,
                        0.00899999999999999932,
                        0.00899999999999999932,
                        0.00899999999999999932,
                        0.00899999999999999932,
                        0.00899999999999999932,
                        0.00899999999999999932,
                        0.00899999999999999932]


three_link_solve_times = [0.040000000000000000833,
                          0.040000000000000000833,
                          0.040000000000000000833,
                          0.040000000000000000833,
                          0.040000000000000000833,
                          0.040000000000000000833,
                          0.040000000000000000833,
                          0.040000000000000000833,
                          0.040000000000000000833,
                          0.040000000000000000833]

four_link_solve_times = [0.12399999999999999911,
                         0.11600000000000000588,
                         0.11600000000000000588,
                         0.11700000000000000677,
                         0.11600000000000000588,
                         0.11700000000000000677,
                         0.11600000000000000588,
                         0.11600000000000000588,
                         0.11600000000000000588,
                         0.11600000000000000588]

five_link_solve_times = [0.23100000000000001088,
                         0.23100000000000001088,
                         0.23100000000000001088,
                         0.23000000000000000999,
                         0.23100000000000001088,
                         0.23100000000000001088,
                         0.23100000000000001088,
                         0.23300000000000001266,
                         0.23100000000000001088,
                         0.23100000000000001088]

kinova_solve_times = [0.12900000000000000355,
                      0.12900000000000000355,
                      0.13000000000000000444,
                      0.13000000000000000444,
                      0.13000000000000000444,
                      0.13000000000000000444,
                      0.12900000000000000355,
                      0.12900000000000000355,
                      0.12900000000000000355,
                      0.12900000000000000355]

bimanual_kinova_solve_times = [1.125,
                               1.1149999999999999911,
                               1.1000000000000000888,
                               1.098000000000000087,
                               1.1040000000000000924,
                               1.1029999999999999805,
                               1.1060000000000000941,
                               1.0989999999999999769,
                               1.1009999999999999787,
                               1.1009999999999999787]

trimanual_kinova_solve_times = [10.605000000000000426,
                                6.7069999999999998508,
                                6.4429999999999996163,
                                6.5030000000000001137,
                                6.3920000000000003482,
                                6.4619999999999997442,
                                6.4279999999999999361,
                                6.4249999999999998224,
                                6.4359999999999999432,
                                6.3970000000000002416]

# Data processing

# Mean solve times
one_link_mean = np.mean(one_link_solve_times)
two_link_mean = np.mean(two_link_solve_times)
three_link_mean = np.mean(three_link_solve_times)
four_link_mean = np.mean(four_link_solve_times)
five_link_mean = np.mean(five_link_solve_times)
kinova_mean = np.mean(kinova_solve_times)
bimanual_kinova_mean = np.mean(bimanual_kinova_solve_times)
trimanual_kinova_mean = np.mean(trimanual_kinova_solve_times)

# Std solve times
one_link_std = np.std(one_link_solve_times)
two_link_std = np.std(two_link_solve_times)
three_link_std = np.std(three_link_solve_times)
four_link_std = np.std(four_link_solve_times)
five_link_std = np.std(five_link_solve_times)
kinova_std = np.std(kinova_solve_times)
bimanual_kinova_std = np.std(bimanual_kinova_solve_times)
trimanual_kinova_std = np.std(trimanual_kinova_solve_times)

print("Mean solve times")
print("one_link_mean: ", one_link_mean)
print("two_link_mean: ", two_link_mean)
print("three_link_mean: ", three_link_mean)
print("four_link_mean: ", four_link_mean)
print("five_link_mean: ", five_link_mean)
print("kinova_mean: ", kinova_mean)
print("bimanual_kinova_mean: ", bimanual_kinova_mean)
print("trimanual_kinova_mean: ", trimanual_kinova_mean)

print("Std solve times")
print("one_link_std: ", one_link_std)
print("two_link_std: ", two_link_std)
print("three_link_std: ", three_link_std)
print("four_link_std: ", four_link_std)
print("five_link_std: ", five_link_std)
print("kinova_std: ", kinova_std)
print("bimanual_kinova_std: ", bimanual_kinova_std)
print("trimanual_kinova_std: ", trimanual_kinova_std)





