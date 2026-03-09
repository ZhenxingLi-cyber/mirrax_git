from serial_rec_send import SerialRecSend


class MIRRAXstm32():
    def __init__(self):
        self.user_ser=SerialRecSend(["<10h12f"])

    def get_rc_channels(self):
        """
        返回10维列表,表示遥控器10个通道的值
        """
        ret = []
        for i in range(10):
            ret.append(self.user_ser.rec_data[0][0][i])
        return ret
    def get_wheel_velocity(self):
        """
        返回4维列表,表示4个轮子的转速 单位rad/s
        """
        ret = []
        for i in range(4):
            ret.append(self.user_ser.rec_data[0][0][i+10])
        return ret
    def get_wheel_total_angle(self):
        """
        返回4维列表,表示4个轮子总的转动角度 单位rad
        """
        ret = []
        for i in range(4):
            ret.append(self.user_ser.rec_data[0][0][i+10+4])
        return ret
    def get_joint_velocity(self):
        """
        返回2维列表,表示2个关节的转速 单位rad/s
        """
        ret = []
        for i in range(2):
            ret.append(self.user_ser.rec_data[0][0][i+10+4+4])
        return ret
    def get_joint_angle(self):
        """
        返回2维列表,表示2个关节的角度 单位rad
        """
        ret = []
        for i in range(2):
            ret.append(self.user_ser.rec_data[0][0][i+10+4+4+2])
        return ret
    
    def cmd_to_mcu(self,wheel1_vel,wheel2_vel,wheel3_vel,wheel4_vel,joint1_vel,joint2_vel):
        self.user_ser.add_to_send_buf("<f",wheel1_vel)
        self.user_ser.add_to_send_buf("<f",wheel2_vel)
        self.user_ser.add_to_send_buf("<f",wheel3_vel)
        self.user_ser.add_to_send_buf("<f",wheel4_vel)
        self.user_ser.add_to_send_buf("<f",joint1_vel)
        self.user_ser.add_to_send_buf("<f",joint2_vel)
        self.user_ser.send()