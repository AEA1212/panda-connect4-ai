# Connect Four: printed board (grid + 2 towers), the robot's (red) disc holder and 22 discs
board(table): { pose: [-0.147, 0.2493, 0.0613], shape: marker, size: [0.1], simulate: false }
grid(board): { pose: [0.042, -0.0493, 0.0307], shape: marker, size: [0.06], simulate: false }
grid_mesh(grid): { pose: [0.105, 0, 0.07], mesh: <meshes/grid.ply>, color: [0.08, 0.28, 0.85], simulate: false }
grid_plate_front(grid): { pose: [0.105, -0.0068, 0.07], shape: box, size: [0.245, 0.004, 0.19], color: [0, 0, 0, 0], contact: 1, simulate: true }
grid_plate_back(grid): { pose: [0.105, 0.0068, 0.07], shape: box, size: [0.245, 0.004, 0.19], color: [0, 0, 0, 0], contact: 1, simulate: true }
grid_divider_1(grid): { pose: [0.0175, 0, 0.075], shape: box, size: [0.004, 0.0096, 0.18], color: [0, 0, 0, 0], contact: 1, simulate: true }
grid_divider_2(grid): { pose: [0.0525, 0, 0.075], shape: box, size: [0.004, 0.0096, 0.18], color: [0, 0, 0, 0], contact: 1, simulate: true }
grid_divider_3(grid): { pose: [0.0875, 0, 0.075], shape: box, size: [0.004, 0.0096, 0.18], color: [0, 0, 0, 0], contact: 1, simulate: true }
grid_divider_4(grid): { pose: [0.1225, 0, 0.075], shape: box, size: [0.004, 0.0096, 0.18], color: [0, 0, 0, 0], contact: 1, simulate: true }
grid_divider_5(grid): { pose: [0.1575, 0, 0.075], shape: box, size: [0.004, 0.0096, 0.18], color: [0, 0, 0, 0], contact: 1, simulate: true }
grid_divider_6(grid): { pose: [0.1925, 0, 0.075], shape: box, size: [0.004, 0.0096, 0.18], color: [0, 0, 0, 0], contact: 1, simulate: true }
grid_wall_l(grid): { pose: [-0.0165, 0, 0.075], shape: box, size: [0.002, 0.0096, 0.18], color: [0, 0, 0, 0], contact: 1, simulate: true }
grid_wall_r(grid): { pose: [0.2265, 0, 0.075], shape: box, size: [0.002, 0.0096, 0.18], color: [0, 0, 0, 0], contact: 1, simulate: true }
grid_bar(grid): { pose: [0.105, 0, -0.02], shape: box, size: [0.245, 0.0096, 0.01], color: [0, 0, 0, 0], contact: 1, simulate: true }
tower_left(board): { pose: [0, -0.0493, -0.0113], mesh: <meshes/tower.ply>, color: [0.08, 0.28, 0.85], simulate: false }
tower_left_post(grid): { pose: [-0.0451, 0, 0.07], shape: box, size: [0.0418, 0.0176, 0.2], color: [0, 0, 0, 0], contact: 1, simulate: true }
tower_left_foot(grid): { pose: [-0.042, 0, -0.036], shape: box, size: [0.06, 0.15, 0.012], color: [0, 0, 0, 0], contact: 1, simulate: true }
tower_left_arm(grid): { pose: [0.0465, 0, -0.0395], shape: box, size: [0.117, 0.012, 0.005], color: [0, 0, 0, 0], contact: 1, simulate: true }
tower_right(board): { pose: [0.294, -0.0493, -0.0113, 0, 0, 0, 1], mesh: <meshes/tower.ply>, color: [0.08, 0.28, 0.85], simulate: false }
tower_right_post(grid): { pose: [0.2551, 0, 0.07], shape: box, size: [0.0418, 0.0176, 0.2], color: [0, 0, 0, 0], contact: 1, simulate: true }
tower_right_foot(grid): { pose: [0.252, 0, -0.036], shape: box, size: [0.06, 0.15, 0.012], color: [0, 0, 0, 0], contact: 1, simulate: true }
tower_right_arm(grid): { pose: [0.1635, 0, -0.0395], shape: box, size: [0.117, 0.012, 0.005], color: [0, 0, 0, 0], contact: 1, simulate: true }
# ArUco on the feet (board base), facing up, marker top towards the back (+y): TL TR BR BL
aruco_0(board): { pose: [0, 0, 0], shape: quad, size: [0.04, 0.04], aruco_id: 0 }
aruco_1(board): { pose: [0.294, 0, 0], shape: quad, size: [0.04, 0.04], aruco_id: 1 }
aruco_2(board): { pose: [0.294, -0.0986, 0], shape: quad, size: [0.04, 0.04], aruco_id: 2 }
aruco_3(board): { pose: [0, -0.0986, 0], shape: quad, size: [0.04, 0.04], aruco_id: 3 }
# ArUco on the post faces, 2 per face (top: next to the grid top, bottom: above the feet)
# front face (robot side, facing -y): TL TR BR BL seen from the front
aruco_4(board): { pose: [0, -0.0574, 0.1802, 0.707107, 0.707107, 0, 0], shape: quad, size: [0.04, 0.04], aruco_id: 4 }
aruco_5(board): { pose: [0.294, -0.0574, 0.1802, 0.707107, 0.707107, 0, 0], shape: quad, size: [0.04, 0.04], aruco_id: 5 }
aruco_6(board): { pose: [0.294, -0.0574, 0.0467, 0.707107, 0.707107, 0, 0], shape: quad, size: [0.04, 0.04], aruco_id: 6 }
aruco_7(board): { pose: [0, -0.0574, 0.0467, 0.707107, 0.707107, 0, 0], shape: quad, size: [0.04, 0.04], aruco_id: 7 }
# back face (facing +y): TL TR BR BL seen from the back (right tower on the left)
aruco_8(board): { pose: [0.294, -0.0412, 0.1802, 0, 0, 0.707107, 0.707107], shape: quad, size: [0.04, 0.04], aruco_id: 8 }
aruco_9(board): { pose: [0, -0.0412, 0.1802, 0, 0, 0.707107, 0.707107], shape: quad, size: [0.04, 0.04], aruco_id: 9 }
aruco_10(board): { pose: [0, -0.0412, 0.0467, 0, 0, 0.707107, 0.707107], shape: quad, size: [0.04, 0.04], aruco_id: 10 }
aruco_11(board): { pose: [0.294, -0.0412, 0.0467, 0, 0, 0.707107, 0.707107], shape: quad, size: [0.04, 0.04], aruco_id: 11 }
# red disc holder and discs
holder_red(table): { pose: [-0.18, 0.08, 0.0693], shape: marker, size: [0.1], simulate: false }
holder_red_half_a(holder_red): { pose: [0.0775, -0.0275, -0.0193], mesh: <meshes/holder_half.ply>, color: [0.3, 0.3, 0.33], simulate: false }
holder_red_half_b(holder_red): { pose: [0.2825, -0.0275, -0.0193, 0, 0, 0, 1], mesh: <meshes/holder_half.ply>, color: [0.3, 0.3, 0.33], simulate: false }
holder_red_base(holder_red): { pose: [0.18, -0.0275, -0.0173], shape: box, size: [0.31, 0.076, 0.004], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_pad_l(holder_red): { pose: [0, -0.0275, -0.0093], shape: box, size: [0.05, 0.105, 0.02], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_pad_r(holder_red): { pose: [0.36, -0.0275, -0.0093], shape: box, size: [0.05, 0.105, 0.02], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_band0(holder_red): { pose: [0.18, -0.06325, -0.0073], shape: box, size: [0.31, 0.0045, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_band1(holder_red): { pose: [0.18, -0.0275, -0.0073], shape: box, size: [0.31, 0.003, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_band2(holder_red): { pose: [0.18, 0.00825, -0.0073], shape: box, size: [0.31, 0.0045, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib0_1(holder_red): { pose: [0.045, -0.045, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib0_2(holder_red): { pose: [0.075, -0.045, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib0_3(holder_red): { pose: [0.105, -0.045, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib0_4(holder_red): { pose: [0.135, -0.045, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib0_5(holder_red): { pose: [0.165, -0.045, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib0_6(holder_red): { pose: [0.195, -0.045, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib0_7(holder_red): { pose: [0.225, -0.045, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib0_8(holder_red): { pose: [0.255, -0.045, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib0_9(holder_red): { pose: [0.285, -0.045, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib0_10(holder_red): { pose: [0.315, -0.045, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib1_1(holder_red): { pose: [0.045, -0.01, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib1_2(holder_red): { pose: [0.075, -0.01, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib1_3(holder_red): { pose: [0.105, -0.01, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib1_4(holder_red): { pose: [0.135, -0.01, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib1_5(holder_red): { pose: [0.165, -0.01, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib1_6(holder_red): { pose: [0.195, -0.01, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib1_7(holder_red): { pose: [0.225, -0.01, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib1_8(holder_red): { pose: [0.255, -0.01, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib1_9(holder_red): { pose: [0.285, -0.01, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
holder_red_rib1_10(holder_red): { pose: [0.315, -0.01, -0.0073], shape: box, size: [0.021, 0.032, 0.016], color: [0, 0, 0, 0], contact: 1, simulate: true }
aruco_12(holder_red): { pose: [0, 0, 0], shape: quad, size: [0.04, 0.04], aruco_id: 12 }
aruco_13(holder_red): { pose: [0.36, 0, 0], shape: quad, size: [0.04, 0.04], aruco_id: 13 }
aruco_14(holder_red): { pose: [0.36, -0.055, 0], shape: quad, size: [0.04, 0.04], aruco_id: 14 }
aruco_15(holder_red): { pose: [0, -0.055, 0], shape: quad, size: [0.04, 0.04], aruco_id: 15 }
disc_red_0: { pose: [-0.1500, 0.0700, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_1: { pose: [-0.1200, 0.0700, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_2: { pose: [-0.0900, 0.0700, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_3: { pose: [-0.0600, 0.0700, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_4: { pose: [-0.0300, 0.0700, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_5: { pose: [0.0000, 0.0700, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_6: { pose: [0.0300, 0.0700, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_7: { pose: [0.0600, 0.0700, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_8: { pose: [0.0900, 0.0700, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_9: { pose: [0.1200, 0.0700, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_10: { pose: [0.1500, 0.0700, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_11: { pose: [-0.1500, 0.0350, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_12: { pose: [-0.1200, 0.0350, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_13: { pose: [-0.0900, 0.0350, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_14: { pose: [-0.0600, 0.0350, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_15: { pose: [-0.0300, 0.0350, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_16: { pose: [0.0000, 0.0350, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_17: { pose: [0.0300, 0.0350, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_18: { pose: [0.0600, 0.0350, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_19: { pose: [0.0900, 0.0350, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_20: { pose: [0.1200, 0.0350, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
disc_red_21: { pose: [0.1500, 0.0350, 0.669, 0.500000, -0.500000, 0.500000, -0.500000], shape: cylinder, size: [0.008, 0.015], color: [0.85, 0.08, 0.08], contact: 1, mass: 0.006, inertia: [3.695e-07, 3.695e-07, 6.75e-07] }
