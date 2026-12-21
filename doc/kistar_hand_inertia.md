# KISTAR Hand — Link Inertia

Source: `robots/hands/kistar_hand/kistar_hand_right.urdf` (link frame, URDF `<inertial>`)

Units: mass **g**, inertia **g·mm²**, COM **mm**.

Index / Middle / Ring finger links share the same mesh & inertia; one row per unique part. Pad links (mass 0) omitted.

| 파트명 | URDF link | mass (g) | COM x | COM y | COM z | ixx | iyy | izz | ixy | ixz | iyz |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Palm | `right_hand_base_link` | 154.76 | -16.69 | 0.79 | -28.62 | 327051.82 | 351002.57 | 163231.5 | -10500.22 | 53860.46 | -3370.09 |
| Thumb_Basemotor | `right_hand_thumb_base_link` | 19.04 | 10.02 | 0.44 | 0 | 1068.28 | 1538.06 | 1237.74 | 2.43 | 0 | 0 |
| Thumb_Link_0 | `right_hand_thumb_0_link` | 24.23 | -7.529 | 21.432 | 0 | 2492.57 | 1879.44 | 3081.51 | 211.67 | -0 | 0 |
| Thumb_Link_1 | `right_hand_thumb_1_link` | 1.91 | -1.579 | 3.441 | -0 | 213.98 | 209.7 | 53.29 | -5.02 | 0 | 0 |
| Thumb_Link_2 | `right_hand_thumb_2_link` | 18.27 | -1.664 | 16.751 | -0 | 3137.91 | 1075.56 | 2592.07 | -0.02 | 0.01 | 0.01 |
| Thumb_Tip_Bracket | `right_hand_thumb_3_link` | 7.19 | -1.377 | 6.22 | -0 | 735.6 | 712.33 | 200.5 | 22.13 | -0 | -0 |
| Tip | `right_hand_thumb_3_tip_link` | 7.19 | -2 | 18.148 | 0.001 | 302.72 | 268.97 | 302.82 | -0 | -0 | 0.01 |
| Basemotor | `right_hand_index_base_link` | 19.04 | 13.38 | 0.95 | -2.07 | 1112.22 | 1993.82 | 1645.91 | -61.57 | 37.48 | -5.8 |
| Link_0 | `right_hand_index_0_link` | 4.73 | -3.53 | 0 | 9.48 | 344.42 | 441.12 | 561.23 | 0 | -59.71 | 0 |
| Link_1 | `right_hand_index_1_link` | 35.49 | -1.66 | 0 | 16.75 | 6113.09 | 5052.5 | 2092.28 | 0 | 2.33 | 0 |
| Link_2 | `right_hand_index_2_link` | 3 | -1.461 | -0.001 | 6.597 | 328.64 | 82.57 | 321.89 | -0 | 8.87 | 0 |
| Finger_Motor | `right_hand_index_2_motor_link` | 15 | -1.63 | 0 | -6.779 | 1095.81 | 759.02 | 771.08 | -0 | -2.78 | -0.01 |
| Tip_Bracket | `right_hand_index_3_link` | 7.19 | -1.37 | 0 | 6.21 | 736.54 | 201.17 | 712.77 | 0 | 22.27 | 0 |
| Tip_Silicone | `right_hand_index_3_tip_link` | 7.19 | 0 | 0 | 8.16 | 303.78 | 303.78 | 270.29 | 0 | 0 | 0 |
