#!/usr/bin/env python3

# Check that each drone node is publishing positions:
# ros2 topic list

# Should see etc:
# /cf_1/drone_positions
# /cf_2/drone_positions

# To run one drone
# ros2 run icuas26_competition competitor.py --ros-args -p role_name:=1

# Echo a drones position:
# ros2 topic echo /cf_1/drone_positions

# Echo the log messages from competitor nodes to verify distance adjustments: to watch formation logs
# ros2 topic echo /rosout | grep "Too close\|Too far"

import math
from threading import Lock

class FormationController:
    def __init__(self, role_name, logger=None, min_dist=0.5, max_dist=3.0, adjust_speed=0.3):
        self.role_name = role_name
        self.other_drones_positions = {}
        self.position_lock = Lock()
        self.formation_min_dist = min_dist
        self.formation_max_dist = max_dist
        self.formation_adjustment_speed = adjust_speed
        self.logger = logger

    def update_other_drone_position(self, other_role, pos):
        with self.position_lock:
            self.other_drones_positions[other_role] = pos

    def adjust_position(self, my_pos):
        with self.position_lock:
            new_x, new_y, new_z = my_pos
            adjusted = False
            print(f"[{self.role_name}] Formation Current position: {my_pos}")
            # print other drones position count
            print(f"[{self.role_name}] Other drones positions count: {len(self.other_drones_positions)}")

            for other_id, pos in self.other_drones_positions.items():
                dx = pos[0] - new_x
                dy = pos[1] - new_y
                dz = pos[2] - new_z
                dist = math.sqrt(dx**2 + dy**2 + dz**2)
                if dist < self.formation_min_dist:
                    factor = (self.formation_min_dist - dist) / dist * self.formation_adjustment_speed
                    new_x -= dx * factor
                    new_y -= dy * factor
                    new_z -= dz * factor
                    adjusted = True
                    msg = f"[{self.role_name}] Too close to drone {other_id}, moving away."
                    if self.logger:
                        self.logger.info(msg)
                    else:
                        print(msg)
                elif dist > self.formation_max_dist:
                    factor = (dist - self.formation_max_dist) / dist * self.formation_adjustment_speed
                    new_x += dx * factor
                    new_y += dy * factor
                    new_z += dz * factor
                    adjusted = True
                    msg = f"[{self.role_name}] Too far from drone {other_id}, moving closer."
                    if self.logger:
                        self.logger.info(msg)
                    else:
                        print(msg)
            if new_z<1.0:
                new_z=1.0
                adjusted = True
                msg = f"[{self.role_name}] Below minimum altitude, adjusting height."
                if self.logger:
                    self.logger.info(msg)
                else:
                    print(msg)
            if adjusted:
                return [new_x, new_y, new_z]
            return None



# # Terminal Test
# def test_formation_controller():
#     fc = FormationController("cf_1")
#     my_pos = [0.0, 0.0, 0.0]

#     # Simulate other drones
#     fc.update_other_drone_position("cf_2", [0.2, 0.0, 0.0])
#     fc.update_other_drone_position("cf_3", [5.0, 0.0, 0.0])

#     # Apply adjustment
#     for i in range(5):
#         new_pos = fc.adjust_position(my_pos)
#         if new_pos:
#             print(f"Adjusted position: {new_pos}")
#             my_pos = new_pos
#         else:
#             print("No adjustment needed.")

# if __name__ == "__main__":
    # test_formation_controller()
