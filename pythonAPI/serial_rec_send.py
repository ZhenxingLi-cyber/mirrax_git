import serial,time
import serial.tools.list_ports
import threading
import struct

wCRC_Table = [
        0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf,
        0x8c48, 0x9dc1, 0xaf5a, 0xbed3, 0xca6c, 0xdbe5, 0xe97e, 0xf8f7,
        0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,
        0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876,
        0x2102, 0x308b, 0x0210, 0x1399, 0x6726, 0x76af, 0x4434, 0x55bd,
        0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,
        0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c,
        0xbdcb, 0xac42, 0x9ed9, 0x8f50, 0xfbef, 0xea66, 0xd8fd, 0xc974,
        0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,
        0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3,
        0x5285, 0x430c, 0x7197, 0x601e, 0x14a1, 0x0528, 0x37b3, 0x263a,
        0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,
        0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9,
        0xef4e, 0xfec7, 0xcc5c, 0xddd5, 0xa96a, 0xb8e3, 0x8a78, 0x9bf1,
        0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,
        0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70,
        0x8408, 0x9581, 0xa71a, 0xb693, 0xc22c, 0xd3a5, 0xe13e, 0xf0b7,
        0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,
        0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036,
        0x18c1, 0x0948, 0x3bd3, 0x2a5a, 0x5ee5, 0x4f6c, 0x7df7, 0x6c7e,
        0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,
        0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd,
        0xb58b, 0xa402, 0x9699, 0x8710, 0xf3af, 0xe226, 0xd0bd, 0xc134,
        0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,
        0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3,
        0x4a44, 0x5bcd, 0x6956, 0x78df, 0x0c60, 0x1de9, 0x2f72, 0x3efb,
        0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,
        0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a,
        0xe70e, 0xf687, 0xc41c, 0xd595, 0xa12a, 0xb0a3, 0x8238, 0x93b1,
        0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,
        0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330,
        0x7bc7, 0x6a4e, 0x58d5, 0x495c, 0x3de3, 0x2c6a, 0x1ef1, 0x0f78
        ]

def get_crc16_check_sum(data, crc=0xFFFF):
    for byte in data:
        crc = (crc >> 8) ^ wCRC_Table[(crc ^ byte) & 0xFF]
    return crc

def verify_crc16_check_sum(data):
    if len(data) <= 2:
        return False
    expected_crc = get_crc16_check_sum(data[:-2])
    return (expected_crc & 0xFF) == data[-2] and ((expected_crc >> 8) & 0xFF) == data[-1]

class SerialRecSend():
    def __init__(self,rec_struct_list):
        '''
        ...
        '''

        '''
        Send
        '''
        self.send_header=bytearray([0x3a])
        self.send_tail=bytearray([0x4a])
        self.send_data_buffer=bytearray()
        '''
        Receive
        '''
        self.rec_header=bytearray([0x4a])
        self.rec_tail=bytearray([0x6a])
        self.rec_struct_list=rec_struct_list#记录接收结构体类型  #不包括crc16校验
        self.rec_num=len(self.rec_struct_list)#接收结构体类型数量
        self.rec_struct_len_list=list()#记录接收结构体长度
        for i in range(self.rec_num):
            r_s_len=struct.calcsize(self.rec_struct_list[i])
            self.rec_struct_len_list.append(r_s_len)
        # self.rec_thread=threading.Thread(target=self.data_fbk,args=(self,),daemon=True)#接收线程
        self.rec_thread=threading.Thread(target=self.data_fbk,daemon=True)#接收线程
        self.stop_event=threading.Event()
        self.rec_buffer=bytearray()#接收缓冲区
        #数据存储
        self.rec_data_buffer_len=10
        self.rec_data=[[] for _ in range(self.rec_num)]#[对应结构体编号][数据存储编号0~buffer_len 0代表最新数据]
        self.rec_data_raw=[[] for _ in range(self.rec_num)]
        '''
        Serial
        '''
        #查找串口
        ports = serial.tools.list_ports.comports()
        while len(ports) == 0:
            ports = serial.tools.list_ports.comports()
            print("waiting devices")
            time.sleep(1)
        target_found_flag=0
        for port in ports:
            print(f"find device:{port.description}")
            if "STM" in port.description:
                target_port=port
                target_found_flag=1
                break
        if target_found_flag == 0:
            print("No device found")
        else:
            print(f"find target port {target_port.device}")
            self.ser=serial.Serial(target_port.device)
    def data_fbk(self):
        while not self.stop_event.is_set():
            all_bytes=self.ser.read(self.ser.in_waiting)
            if(all_bytes):
                self.rec_buffer.extend(all_bytes)
                while len(self.rec_buffer)>=(min(self.rec_struct_len_list)+2+2):#剩余字节数大于可能收到的最小结构体的长度(包括头尾帧+crc16)
                    if(self.rec_buffer[0]==self.rec_header[0]):
                        tail_fit_flag=0
                        struct_index=0
                        tail_index=0
                        for i in range(self.rec_num):
                            tail_index = self.rec_struct_len_list[i]+1+2
                            if(len(self.rec_buffer)>tail_index):
                                if(self.rec_buffer[tail_index]==self.rec_tail[0]):
                                    tail_fit_flag=1
                                    struct_index=i
                                    break
                        if(tail_fit_flag==0):
                            self.rec_buffer.pop(0)
                        else:
                            if verify_crc16_check_sum(self.rec_buffer[1:(self.rec_struct_len_list[struct_index]+2+1)]):
                                self.rec_data_raw[struct_index].insert(0,self.rec_buffer[1:(self.rec_struct_len_list[struct_index]+1)])
                                temp_data=struct.unpack(self.rec_struct_list[struct_index],self.rec_data_raw[struct_index][0])
                                self.rec_data[struct_index].insert(0,temp_data)
                                if len(self.rec_data[struct_index])>self.rec_data_buffer_len:
                                    self.rec_data[struct_index].pop(-1)
                                del self.rec_buffer[:tail_index]
                                ##print
                                # print(struct_index)
                                # print(self.rec_data[struct_index][0])
                    else:
                        self.rec_buffer.pop(0)
    def start_rec(self):
        self.rec_thread.start()
    def stop_rec(self):
        self.stop_event.set()
    '''struct index : 发送数据结构编号'''
    def add_to_send_buf(self,type,data):
        temp_bytes=struct.pack(type,data)
        self.send_data_buffer.extend(bytearray(temp_bytes))
    def send(self):
        crc16=get_crc16_check_sum(self.send_data_buffer)
        crc_bytes=struct.pack("<H",crc16)
        temp_buf=bytearray()
        temp_buf.extend(self.send_header)
        temp_buf.extend(self.send_data_buffer)
        temp_buf.extend(bytearray(crc_bytes))
        temp_buf.extend(self.send_tail)
        self.ser.write(temp_buf)
        self.send_data_buffer.clear()

if __name__ == '__main__':
    usr_ser=SerialRecSend(["<Bf","<3f"])
    usr_ser.start_rec()
    count=0
    while 1:
        # for i in range(30):
        #     if (i==15) and (count%2==0):
        #         usr_ser.add_to_send_buf("<B",180)
        #     else:
        #         usr_ser.add_to_send_buf("<B",0)
        # usr_ser.send()
        print(usr_ser.rec_data[1][0])
        time.sleep(1)
        count+=1
        print(count)
