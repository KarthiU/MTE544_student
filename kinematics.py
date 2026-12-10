import numpy as np


# Mecanum wheel kinematics
#
# The full robot model (wheel positions, roller orientations, chassis) is in
# final_project_handout.pdf, section "The robot".
#
class mecanum_kinematics:


    def __init__(self, wheel_radius=0.05, lx=0.10, ly=0.10, max_wheel_speed=12.0):

        # TODO Part 1: Complete the missing parts
        self.r=wheel_radius
        self.lx=lx 
        self.ly=ly
        self.max_wheel_speed=max_wheel_speed

    # body twist (vx, vy, w) -> wheel angular speeds [rad/s], numpy array (fl, fr, rl, rr)
    def inverse_kinematics(self, vx, vy, w):
        # TODO Part 1: implement the inverse kinematics
        # (body twist -> wheel angular velocities in order).
        
        GAMMA = np.pi / 4  # 45 degrees in radians (angle of rollers)
        NUM_WHEELS = 4
        wheel_speeds = np.zeros(NUM_WHEELS)

        
        # create arr for 4 wheels
        # order is front left, front right back right back left 
        # gamma, lx, and ly derived from given diagram 
        robot_wheels = [ 
            [self.lx, self.ly, -GAMMA], # fl 
            [self.lx, -self.ly, GAMMA], # fr 
            [-self.lx, self.ly, GAMMA], # rl 
            [-self.lx, -self.ly, -GAMMA] # rr 
        ]

        # iterate through the wheels 
        for i in range(NUM_WHEELS): 
            x_i, y_i, gamma_i = robot_wheels[i] 
            # DERIVATAION 
            # for single wheel (from lectures)
            #
            # v^w = [v_x^w] = v_drive [1] + v_slide [-sin(gamma)]
            #       [v_y^w]           [0]           [ cos(gamma)]
            #
            # v_drive = v_x^w + v_y^w sin(gamma)/cos(gamma) = v_x^w + v_y^w tan(gamma)
            # u = v_drive/r
            # Note that we are provided v_x^r, v_y^r, w body twists of the base link

            # Movement of robot in relation to ith wheel
            # (v^i)^s = w_hat(p_i^s - q)+ v^s  = w_hat R_r^s p_i^r + v^s

            # Also, (v^i)^s = R_{w_i}^s (v^i)^{w_i} = R_r^s R_{w_i}^r (v^i)^{w_i}
            # And using our diagram we can built the following rotation matrices 
            # R_r^s = [cos(theta) -sin(theta)]    R_{w_i}^r = [cos(beta_i) -sin(beta_i)] = I
            #         [sin(theta)  cos(theta)]                [sin(beta_i)  cos(beta_i)]

            # Rearranging & plugging in our 1st eqn of (v^i)^s
            #
            # (v^i)^{w_i} = (R_r^s)^T w_hat R_r^s p_i^r + (R_r^s)^T v^s
            #             = w_hat p_i^r + v^r (reduced via trig identiies and identificaiton)
            #
            # [(v_x^i)^{w_i}] = [0 -w] [x_i^r] + [v_x^r]
            # [(v_y^i)^{w_i}]   [w  0] [y_i^r]   [v_y^r]
            #
            # (v_x^i)^{w_i} = v_x^r - w y_i^r
            # (v_y^i)^{w_i} = v_y^r + w x_i^r

            vx_i = vx - w * y_i
            vy_i = vy + w * x_i

            # then from before, where we found
            # v_{drive,i} = (v_x^i)^{w_i} +  tan(gamma_i)*  (v_y^i)^{w_i}
            v_drive = vx_i + np.tan(gamma_i) * vy_i

            # u_i = v_{drive,i}/r = [v_x^r - w y_i^r + (v_y^r + w x_i^r) tan(gamma_i)]/r
            wheel_speeds[i] = v_drive / self.r

        return wheel_speeds


    # Scale ALL the wheels by the same factor so that the fastest one respects
    # max_wheel_speed. Clipping each wheel on its own would change the ratios between
    # the wheels, and the robot would move in another direction than the one commanded.
    def saturate(self, wheel_speeds):
        wheel_speeds=np.asarray(wheel_speeds, dtype=float)
        peak=np.max(np.abs(wheel_speeds))
        if peak > self.max_wheel_speed:
            wheel_speeds=wheel_speeds * (self.max_wheel_speed / peak)
        return wheel_speeds


    # True when Part 1 is done: lx and ly are set and inverse_kinematics() returns 4 numbers
    def is_implemented(self):
        if self.lx is Ellipsis or self.ly is Ellipsis:
            return False
        out=self.inverse_kinematics(0.0, 0.0, 0.0)
        return out is not None and out is not Ellipsis and np.size(out) == 4


if __name__=="__main__":
    # self-test: the wheel speeds for a few body twists. Check them against the robot model
    # (handout), then drive with teleop_wheels.py: 'w' forward, 'a' strafe LEFT, 'q' turn CCW.
    kin=mecanum_kinematics()

    if not kin.is_implemented():
        print("TODO Part 1: complete mecanum_kinematics in kinematics.py (lx, ly, inverse_kinematics())")
    else:
        for name, twist in [("forward", (0.3, 0, 0)), ("strafe left", (0, 0.3, 0)),
                            ("turn CCW", (0, 0, 1.0)), ("combined", (0.2, -0.1, 0.5))]:
            wheels=kin.inverse_kinematics(*twist)
            print(f"{name:12s} twist (vx, vy, w) = {twist} -> wheels [fl, fr, rl, rr] (rad/s) = {np.round(wheels, 3)}")
