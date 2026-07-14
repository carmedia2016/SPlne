#include "mbed.h"
#include "math_ops.h"
#include <cstring>
#include "leg_message.h"

//接收/发送缓冲区的长度 length of receive/transmit buffers 
#define RX_LEN 66
#define TX_LEN 66

//传出/传入消息的长度 length of outgoing/incoming messages
#define DATA_LEN 30
#define CMD_LEN  66

// Master CAN ID /// 主设备 canID
#define CAN_ID 0x0


/// Value Limits /// 限值
 #define P_MIN -12.5f
 #define P_MAX 12.5f
 #define V_MIN -65.0f
 #define V_MAX 65.0f
 #define KP_MIN 0.0f
 #define KP_MAX 500.0f
 #define KD_MIN 0.0f
 #define KD_MAX 5.0f
 #define T_MIN -18.0f
 #define T_MAX 18.0f
 
 /// Joint Soft Stops /// 软停止联调??????
 #define A_LIM_P 1.5f   //Ab/Ad
 #define A_LIM_N -1.5f
 #define H_LIM_P 5.0f   //hik
 #define H_LIM_N -5.0f
 #define K_LIM_P 0.2f   //kenn
 #define K_LIM_N 7.7f
 #define KP_SOFTSTOP 100.0f
 #define KD_SOFTSTOP 0.4f;

#define ENABLE_CMD 0xFFFF
#define DISABLE_CMD 0x1F1F

spi_data_t spi_data;       //从 SPIne   到 upBoard 的数据  //data from spine to up
spi_command_t spi_command; //从 upBoard 到 SPIne   的数据  //data from up to spine

// spi buffers 
uint16_t rx_buff[RX_LEN]; //接收的SPI数据缓冲区
uint16_t tx_buff[TX_LEN]; //发送的SPI数据缓冲区

DigitalOut led(PC_5); //状态灯？


Serial       pc(PA_2, PA_3);  //串口
CAN          can1(PB_12, PB_13, 1000000);  // CAN1 Rx pin name, CAN Tx pin name 
CAN          can2(PB_8, PB_9, 1000000);    // CAN2 Rx pin name, CAN Tx pin name

CANMessage   rxMsg1, rxMsg2; //
CANMessage   txMsg1, txMsg2; //
CANMessage   a1_can, a2_can, h1_can, h2_can, k1_can, k2_can;    //TX Messages can向每个电机发送的消息 
int                     ledState;
Ticker                  sendCAN;
int                     counter = 0;
volatile bool           msgAvailable = false;
Ticker loop;

int spi_enabled = 0;

//InterruptIn : 当数字输入引脚发生变化时，使用InterruptIn接口触发事件，可以在信号的上升沿（从0变为1）或下降沿（从1变为0）触发中断。
InterruptIn cs(PA_4);   //主机（upboard）控制的spi使能  

//使用DigitalIn接口读取数字输入引脚的值。 逻辑电平为1或0。
DigitalIn estop(PB_15); //软停止按键？

// SPISlave spi(PA_7, PA_6, PA_5, PA_4);


leg_state l1_state, l2_state;;//驱动返回的数据
leg_control l1_control, l2_control; // 下分给驱动的数据

uint16_t x = 0;
uint16_t x2 = 0;
uint16_t count = 0;
uint16_t counter2 = 0;

int control_mode = 1;
int is_standing = 0;
int enabled = 0;

 // generates fake spi data from spi command
void test_control();
void control();
void test_LED();

/// CAN Command Packet Structure ///  can命令包格式
/// 16 bit position command, between -4*pi and 4*pi
/// 12 bit velocity command, between -30 and + 30 rad/s
/// 12 bit kp, between 0 and 500 N-m/rad
/// 12 bit kd, between 0 and 100 N-m*s/rad
/// 12 bit feed forward torque, between -18 and 18 N-m
/// CAN Packet is 8 8-bit words
/// Formatted as follows.  For each quantity, bit 0 is LSB
/// 0: [position[15-8]]
/// 1: [position[7-0]] 
/// 2: [velocity[11-4]]
/// 3: [velocity[3-0], kp[11-8]]
/// 4: [kp[7-0]]
/// 5: [kd[11-4]]
/// 6: [kd[3-0], torque[11-8]]
/// 7: [torque[7-0]]

//将需要下发的控制参数储存进缓冲区
void pack_cmd(CANMessage * msg, joint_control joint){  //下发给驱动的指令
     
     /// limit data to be within bounds ///将数据限制在范围内
     float p_des = fminf1(fmaxf1(P_MIN, joint.p_des), P_MAX);                    
     float v_des = fminf1(fmaxf1(V_MIN, joint.v_des), V_MAX);
     float kp = fminf1(fmaxf1(KP_MIN, joint.kp), KP_MAX);
     float kd = fminf1(fmaxf1(KD_MIN, joint.kd), KD_MAX);
     float t_ff = fminf1(fmaxf1(T_MIN, joint.t_ff), T_MAX);
     /// convert floats to unsigned ints /// 浮点转无符号整数
     uint16_t p_int = float_to_uint(p_des, P_MIN, P_MAX, 16);            
     uint16_t v_int = float_to_uint(v_des, V_MIN, V_MAX, 12);
     uint16_t kp_int = float_to_uint(kp, KP_MIN, KP_MAX, 12);
     uint16_t kd_int = float_to_uint(kd, KD_MIN, KD_MAX, 12);
     uint16_t t_int = float_to_uint(t_ff, T_MIN, T_MAX, 12);
     /// pack ints into the can buffer /// 将转换完成的无符号整数打包到缓冲区
     msg->data[0] = p_int>>8;                                       
     msg->data[1] = p_int&0xFF;
     msg->data[2] = v_int>>4;
     msg->data[3] = ((v_int&0xF)<<4)|(kp_int>>8);
     msg->data[4] = kp_int&0xFF;
     msg->data[5] = kd_int>>4;
     msg->data[6] = ((kd_int&0xF)<<4)|(t_int>>8);
     msg->data[7] = t_int&0xff;
     }
     
/// CAN Reply Packet Structure /// CAN回复报文结构
/// 16 bit position, between -4*pi and 4*pi
/// 12 bit velocity, between -30 and + 30 rad/s
/// 12 bit current, between -40 and 40;
/// CAN Packet is 5 8-bit words
/// Formatted as follows.  For each quantity, bit 0 is LSB
/// 0: [position[15-8]]
/// 1: [position[7-0]] 
/// 2: [velocity[11-4]]
/// 3: [velocity[3-0], current[11-8]]
/// 4: [current[7-0]]

		 //将can接收缓冲区的数据放到 lx_state
void unpack_reply(CANMessage msg, leg_state * leg){  //驱动返回的信息
    /// unpack ints from can buffer /// 从can的缓冲区得到数据
    uint16_t id = msg.data[0];
    uint16_t p_int = (msg.data[1]<<8)|msg.data[2];
    uint16_t v_int = (msg.data[3]<<4)|(msg.data[4]>>4);
    uint16_t i_int = ((msg.data[4]&0xF)<<8)|msg.data[5];
    /// convert uints to floats /// 将uint转换为float
    float p = uint_to_float(p_int, P_MIN, P_MAX, 16);
    float v = uint_to_float(v_int, V_MIN, V_MAX, 12);
    float t = uint_to_float(i_int, -T_MAX, T_MAX, 12);
    
	
    if(id==1){
        leg->a.p = p;
        leg->a.v = v;
        leg->a.t = t;

        }
    else if(id==2){
        leg->h.p = p;
        leg->h.v = v;
        leg->h.t = t;
//			  test_LED();
        }
    else if(id==3){
        leg->k.p = p;
        leg->k.v = v;
        leg->k.t = t;

        }

    } 


// rxISRx函数：CAN读取到数据，放入rxMsgx中，再将rxMsgx的数据进行unpack_reply 存入到lx_state（腿状态） 
 void rxISR1() {
    can1.read(rxMsg1);   //read message into Rx message storage 
    unpack_reply(rxMsg1, &l1_state);
}

void rxISR2(){
    can2.read(rxMsg2);
	
    unpack_reply(rxMsg2, &l2_state);
    }


		// PackAll函数： 将lx_control的a h k数据通过pack_cmd函数，将三个电机a h k的控制指令放入can发送缓冲区
void PackAll(){
    pack_cmd(&a1_can, l1_control.a); 
    pack_cmd(&a2_can, l2_control.a); 
    pack_cmd(&h1_can, l1_control.h); 
    pack_cmd(&h2_can, l2_control.h); 
    pack_cmd(&k1_can, l1_control.k); 
    pack_cmd(&k2_can, l2_control.k); 
    
    }


// 将两根腿（六个电机）的控制指令a1_can, 依次发送各个电机
void WriteAll(){
    //toggle = 1;
    can1.write(a1_can);
    wait(.00002);
    can2.write(a2_can);
    wait(.00002);
    can1.write(h1_can);
    wait(.00002);
    can2.write(h2_can);
    wait(.00002);
    can1.write(k1_can);
    wait(.00002);
    can2.write(k2_can);
    wait(.00002);
    //toggle = 0;
    }



// 发送计数100次打印一下返回的 六个电机的 P
void sendCMD(){
    counter ++;

    PackAll(); //控制指令放入缓冲区

    if(counter>100){
        printf("%.3f %.3f %.3f   %.3f %.3f %.3f\n\r", l1_state.a.p, l1_state.h.p, l1_state.k.p, l2_state.a.p, l2_state.h.p, l2_state.k.p);
        counter = 0 ;
        }
    
    WriteAll(); //控制指令依次发送
    
    }
    

// 控制电机进入 ZERO_POSITION
void Zero(CANMessage * msg){
    msg->data[0] = 0xFF;
    msg->data[1] = 0xFF;
    msg->data[2] = 0xFF;
    msg->data[3] = 0xFF;
    msg->data[4] = 0xFF;
    msg->data[5] = 0xFF;
    msg->data[6] = 0xFF;
    msg->data[7] = 0xFE; //
    WriteAll();
    }

// 控制电机进入MOTOR_MODE
void EnterMotorMode(CANMessage * msg){
    msg->data[0] = 0xFF;
    msg->data[1] = 0xFF;
    msg->data[2] = 0xFF;
    msg->data[3] = 0xFF;
    msg->data[4] = 0xFF;
    msg->data[5] = 0xFF;
    msg->data[6] = 0xFF;
    msg->data[7] = 0xFC; //
    //WriteAll();
    }
 
// 控制电机进入RESET_MODE
void ExitMotorMode(CANMessage * msg){
    msg->data[0] = 0xFF;
    msg->data[1] = 0xFF;
    msg->data[2] = 0xFF;
    msg->data[3] = 0xFF;
    msg->data[4] = 0xFF;
    msg->data[5] = 0xFF;
    msg->data[6] = 0xFF;
    msg->data[7] = 0xFD; //
    //WriteAll();
    }

//串口中断
void serial_isr(){
     ///处理来自串行终端的键盘命令  handle keyboard commands from the serial terminal ///
     while(pc.readable()){
        char c = pc.getc();
        //led = !led;
        switch(c){
            case(27): // 27 = esc 按键是“esc” 给电机的就是进入RESET_MODE指令
                //loop.detach();
                printf("\n\r exiting motor mode \n\r");
                ExitMotorMode(&a1_can);
                ExitMotorMode(&a2_can);
                ExitMotorMode(&h1_can);
                ExitMotorMode(&h2_can);
                ExitMotorMode(&k1_can);
                ExitMotorMode(&k2_can);
                enabled = 0;
                break;
            case('m'): //按键是“m” 给电机的就是进入MOTOR_MODE指令
                printf("\n\r entering motor mode \n\r");
                EnterMotorMode(&a1_can);
                EnterMotorMode(&a2_can);
                EnterMotorMode(&h1_can);
                EnterMotorMode(&h2_can);
                EnterMotorMode(&k1_can);
                EnterMotorMode(&k2_can);
                wait(.5);
                enabled = 1;
                //loop.attach(&sendCMD, .001);
                break;
            case('s'): //按键是“s” 直立
                printf("\n\r standing \n\r");
                counter2 = 0;
                is_standing = 1;
                //stand();
                break;
            case('z'):  //按键是“z” 给电机的就是进入ZERO_POSITION指令
                printf("\n\r zeroing \n\r");
                Zero(&a1_can);
                Zero(&a2_can);
                Zero(&h1_can);
                Zero(&h2_can);
                Zero(&k1_can);
                Zero(&k2_can);
                break;
            }
        }
        WriteAll();
        
    }
    
//校验和
uint32_t xor_checksum(uint32_t* data, size_t len)
{
    uint32_t t = 0;
    for(int i = 0; i < len; i++)   
        t = t ^ data[i];  //异或
    return t;
}

// SPI中断
void spi_isr(void)
{
    GPIOC->ODR |= (1 << 8); 
    GPIOC->ODR &= ~(1 << 8); 
    int bytecount = 0;
    SPI1->DR = tx_buff[0];
//    test_control(); //debug:20200603
	
	while(cs == 0) {  //主机下拉cs引脚， 这时候 spi是工作的 spine接收upboard发送过来的数据，放入rx_buff中， 并且就返回的数据tx_buff同时发出去
        if(SPI1->SR&0x1) {
            rx_buff[bytecount] = SPI1->DR;
            bytecount++;
					
  					if(bytecount<TX_LEN) {
                SPI1->DR = tx_buff[bytecount];
            }
        }

    }
     
    // after reading, save into spi_command   读取并保存到spi_command
    // should probably check checksum first!  首先进行校验和
    uint32_t calc_checksum = xor_checksum((uint32_t*)rx_buff,32);   //计算下校验值
    for(int i = 0; i < CMD_LEN; i++)  //将从upboard接收到了rx_buff数据 放入控制电机的指令数据spi_command中
    {
        ((uint16_t*)(&spi_command))[i] = rx_buff[i];
    }
    
    //运行control为下一次迭代填充tx_buff：run control, which fills in tx_buff for the next iteration 
    if(calc_checksum != spi_command.checksum){ //求和校验没通过 那么令 spi_data.flags[1] = 0xdead
        spi_data.flags[1] = 0xdead; 
		}
    //test_control();
    //spi_data.q_abad[0] = 12.0f;
    control();//控制
    PackAll();//写
    WriteAll();

    //for (int i = 0; i<TX_LEN; i++) {
     //   tx_buff[i] = 2*rx_buff[i];
    //}
//    for (int i=0; i<TX_LEN; i++) {
//        //printf("%d ", rx_buff[i]);
//    }
    //printf("\n\r");
}



//软停止联调  软保护？？？
int softstop_joint(joint_state state, joint_control * control, float limit_p, float limit_n){
    if((state.p)>=limit_p){  //大于等于limit_p值
        //control->p_des = limit_p;
        control->v_des = 0.0f;
        control->kp = 0;
        control->kd = KD_SOFTSTOP;  //KD_SOFTSTOP = 0.4f
        control->t_ff += KP_SOFTSTOP*(limit_p - state.p); // t_ff = t_ff + 0.4x（最大值-当前值）
        return 1;
    }
    else if((state.p)<=limit_n){  //小于等于limit_n值
        //control->p_des = limit_n;
        control->v_des = 0.0f;
        control->kp = 0;
        control->kd = KD_SOFTSTOP;  //KD_SOFTSTOP = 0.4f
        control->t_ff += KP_SOFTSTOP*(limit_n - state.p); // t_ff = t_ff + 0.4x(最小值 - 当前值)
        return 1;
    }
    return 0;
    
    }
    
    
//
void control()
{
    //符合flags最低位为1，并且enabled=0， 就给所有电机发 EnterMotorMode 指令
	  //flags[0] 由upboard控制， enabled默认值为1 可以由串口控制，亦可以由下面自动控制
    if(((spi_command.flags[0]&0x1)==1)  && (enabled==0)){  
        enabled = 1;
        EnterMotorMode(&a1_can);
        can1.write(a1_can);
        EnterMotorMode(&a2_can);
        can2.write(a2_can);
        EnterMotorMode(&k1_can);
        can1.write(k1_can);
        EnterMotorMode(&k2_can);
        can2.write(k2_can);
        EnterMotorMode(&h1_can);
        can1.write(h1_can);
        EnterMotorMode(&h2_can);
        can2.write(h2_can);
        printf("e\n\r");
        return;
    }
	  //符合flags最低位为0，并且enabled=1，就给所有电机发 ExitMotorMode 指令
    else if((((spi_command.flags[0]&0x1))==0)  && (enabled==1)){
        enabled = 0;
        ExitMotorMode(&a1_can);
        can1.write(a1_can);
        ExitMotorMode(&a2_can);
        can2.write(a2_can);
        ExitMotorMode(&h1_can);
        can1.write(h1_can);
        ExitMotorMode(&h2_can);
        can2.write(h2_can);
        ExitMotorMode(&k1_can);
        can1.write(k1_can);
        ExitMotorMode(&k2_can);
        can2.write(k2_can);
        printf("x\n\r");
        return;
        }
		
    //将驱动板返回的数据写入spi_data中，用于spi返回给upboard
    spi_data.q_abad[0] = l1_state.a.p;   //P
    spi_data.q_hip[0] = l1_state.h.p;
    spi_data.q_knee[0] = l1_state.k.p;
    spi_data.qd_abad[0] = l1_state.a.v;  //V
    spi_data.qd_hip[0] = l1_state.h.v;
    spi_data.qd_knee[0] = l1_state.k.v;
    
    spi_data.q_abad[1] = l2_state.a.p;
    spi_data.q_hip[1] = l2_state.h.p;
    spi_data.q_knee[1] = l2_state.k.p;
    spi_data.qd_abad[1] = l2_state.a.v;
    spi_data.qd_hip[1] = l2_state.h.v;
    spi_data.qd_knee[1] = l2_state.k.v;
    
    
    
    if(estop==0){  //如果检测到estop == 0，即按键被触发
        //printf("estopped!!!!\n\r");
        memset(&l1_control, 0, sizeof(l1_control));  //下发给驱动板的数据强制设为0
        memset(&l2_control, 0, sizeof(l2_control));  
        spi_data.flags[0] = 0xdead;  // 
        spi_data.flags[1] = 0xdead;  // 
        led = 1;
        }
    
    else{
        led = 0;
        //memset是计算机中C/C++语言初始化函数。作用是将某一块内存中的内容全部设置为指定的值，这个函数通常为新申请的内存做初始化工作。
        //再给电机控制指令赋值前先清空一下 
				memset(&l1_control, 0, sizeof(l1_control)); //将l1_control中当前位置后面的sizeof(l1_control)个字节用 0 替换并返回l1_control
        memset(&l2_control, 0, sizeof(l2_control));
        //赋值操作 将spi接收到的upboard数据 spi_command 赋值给控制驱动的参数lx_control
        l1_control.a.p_des = spi_command.q_des_abad[0];
        l1_control.a.v_des  = spi_command.qd_des_abad[0];
        l1_control.a.kp = spi_command.kp_abad[0];
        l1_control.a.kd = spi_command.kd_abad[0];
        l1_control.a.t_ff = spi_command.tau_abad_ff[0];
        
        l1_control.h.p_des = spi_command.q_des_hip[0];
        l1_control.h.v_des  = spi_command.qd_des_hip[0];
        l1_control.h.kp = spi_command.kp_hip[0];
        l1_control.h.kd = spi_command.kd_hip[0];
        l1_control.h.t_ff = spi_command.tau_hip_ff[0];
        
        l1_control.k.p_des = spi_command.q_des_knee[0];
        l1_control.k.v_des  = spi_command.qd_des_knee[0];
        l1_control.k.kp = spi_command.kp_knee[0];
        l1_control.k.kd = spi_command.kd_knee[0];
        l1_control.k.t_ff = spi_command.tau_knee_ff[0];
        
        l2_control.a.p_des = spi_command.q_des_abad[1];
        l2_control.a.v_des  = spi_command.qd_des_abad[1];
        l2_control.a.kp = spi_command.kp_abad[1];
        l2_control.a.kd = spi_command.kd_abad[1];
        l2_control.a.t_ff = spi_command.tau_abad_ff[1];
        
        l2_control.h.p_des = spi_command.q_des_hip[1];
        l2_control.h.v_des  = spi_command.qd_des_hip[1];
        l2_control.h.kp = spi_command.kp_hip[1];
        l2_control.h.kd = spi_command.kd_hip[1];
        l2_control.h.t_ff = spi_command.tau_hip_ff[1];
        
        l2_control.k.p_des = spi_command.q_des_knee[1];
        l2_control.k.v_des  = spi_command.qd_des_knee[1];
        l2_control.k.kp = spi_command.kp_knee[1];
        l2_control.k.kd = spi_command.kd_knee[1];
        l2_control.k.t_ff = spi_command.tau_knee_ff[1];
        
        //清空spine 返回upboard的 flags
        spi_data.flags[0] = 0;
        spi_data.flags[1] = 0;
				
				// 软保护？ l1_state是否符合（-1.5，1.5）区间 
        spi_data.flags[0] |= softstop_joint(l1_state.a, &l1_control.a, A_LIM_P, A_LIM_N); 
        spi_data.flags[0] |= (softstop_joint(l1_state.h, &l1_control.h, H_LIM_P, H_LIM_N))<<1;
				// 所以 spi_data.flags[0] 4种状态  
				//01 (a不正常 h正常)    a电机控制参数在softstop_joint函数内被强制赋值
				//10 (a正常   h不正常)  h电机控制参数在softstop_joint函数内被强制赋值
				//00 ( a h 均正常在最大值和最小值之间) 
				//11 ( a h 均不正常)    a h 电机控制参数在softstop_joint函数内被强制赋值  
				// 强制赋值 v_des = 0.0f;  kp = 0; kd = KD_SOFTSTOP; t_ff += KP_SOFTSTOP*(limit_n - state.p);
				//KD_SOFTSTOP = 0.4f	t_ff = t_ff + 0.4x(最小值 - 当前值) 或者 t_ff = t_ff + 0.4x（最大值-当前值）
				
				//spi_data.flags[0] |= (softstop_joint(l1_state.k, &l1_control.k, K_LIM_P, K_LIM_N))<<2;
        spi_data.flags[1] |= softstop_joint(l2_state.a, &l2_control.a, A_LIM_P, A_LIM_N);
        spi_data.flags[1] |= (softstop_joint(l2_state.h, &l2_control.h, H_LIM_P, H_LIM_N))<<1;
        //spi_data.flags[1] |= (softstop_joint(l2_state.k, &l2_control.k, K_LIM_P, K_LIM_N))<<2;
        
        //spi_data.flags[0] = 0xbeef;
        //spi_data.flags[1] = 0xbeef;
        //PackAll();
        //WriteAll();
    }
    spi_data.checksum = xor_checksum((uint32_t*)&spi_data,14);  // 求和校验 计算返回upboard的校验值
    for(int i = 0; i < DATA_LEN; i++){  //依次将spi_data 的数据写入给upboard返回的数据缓冲区tx_buff中
        tx_buff[i] = ((uint16_t*)(&spi_data))[i];
		}
    
}
    

//测试
void test_control()
{
    for(int i = 0; i < 2; i++)
    {
        spi_data.q_abad[i] = spi_command.q_des_abad[i] + 1.f;
        spi_data.q_knee[i] = spi_command.q_des_knee[i] + 1.f;
        spi_data.q_hip[i]  = spi_command.q_des_hip[i]  + 1.f;
        
        spi_data.qd_abad[i] = spi_command.qd_des_abad[i] + 1.f;
        spi_data.qd_knee[i] = spi_command.qd_des_knee[i] + 1.f;
        spi_data.qd_hip[i]  = spi_command.qd_des_hip[i]  + 1.f;
    }
    spi_data.flags[0] = 0xdead;
//    spi_data.flags[1] = 0xbeef;
    
    // only do first 56 bytes of message. //仅执行消息的前五十六个字节
    spi_data.checksum = xor_checksum((uint32_t*)&spi_data,14);
    
    for(int i = 0; i < DATA_LEN; i++)
        tx_buff[i] = ((uint16_t*)(&spi_data))[i];
}

// 测试程序是否运行，正常情况下下载程序后LED闪烁几下
void test_LED(void)
{
	//test code running
	  wait_us(10);
		led = 1;	
		wait_us(500000);
		led = 0;
		wait_us(500000);

}

//初始化spi
void init_spi(void){
    SPISlave *spi = new SPISlave(PA_7, PA_6, PA_5, PA_4);  //将SPIne做SPI从机，
    spi->format(16, 0); //配置数据传输格式。
    spi->frequency(12000000); 
    spi->reply(0x0);
	  
    cs.fall(&spi_isr);  //当cs输入出现下降沿时，附加的 spi_isr 函数被调用。
    printf("done\n\r");
}

//给定ahk的data初始值
void given_ahk(void)
{
	  a1_can.data[0] = 0xFF;
    a1_can.data[1] = 0xFF;
		a1_can.data[2] = 0xFF;
		a1_can.data[3] = 0xFF;
		a1_can.data[4] = 0xFF;
		a1_can.data[5] = 0xFF;
		a1_can.data[6] = 0xFF;
		a1_can.data[7] = 0xFD;
		
		a2_can.data[0] = 0xFF;
    a2_can.data[1] = 0xFF;
		a2_can.data[2] = 0xFF;
		a2_can.data[3] = 0xFF;
		a2_can.data[4] = 0xFF;
		a2_can.data[5] = 0xFF;
		a2_can.data[6] = 0xFF;
		a2_can.data[7] = 0xFD;
		
	  h1_can.data[0] = 0xFF;
    h1_can.data[1] = 0xFF;
		h1_can.data[2] = 0xFF;
		h1_can.data[3] = 0xFF;
		h1_can.data[4] = 0xFF;
		h1_can.data[5] = 0xFF;
		h1_can.data[6] = 0xFF;
		h1_can.data[7] = 0xFD;
		
		h2_can.data[0] = 0xFF;
    h2_can.data[1] = 0xFF;
		h2_can.data[2] = 0xFF;
		h2_can.data[3] = 0xFF;
		h2_can.data[4] = 0xFF;
		h2_can.data[5] = 0xFF;
		h2_can.data[6] = 0xFF;
		h2_can.data[7] = 0xFD;	  
	  
		k1_can.data[0] = 0xFF;
    k1_can.data[1] = 0xFF;
		k1_can.data[2] = 0xFF;
		k1_can.data[3] = 0xFF;
		k1_can.data[4] = 0xFF;
		k1_can.data[5] = 0xFF;
		k1_can.data[6] = 0xFF;
		k1_can.data[7] = 0xFD;
	
	  k2_can.data[0] = 0xFF;
    k2_can.data[1] = 0xFF;
		k2_can.data[2] = 0xFF;
		k2_can.data[3] = 0xFF;
		k2_can.data[4] = 0xFF;
		k2_can.data[5] = 0xFF;
		k2_can.data[6] = 0xFF;
		k2_can.data[7] = 0xFD;
}


int main() {
    wait(1);
//    led = 1;
    pc.baud(921600);  //串口波特率
    pc.attach(&serial_isr); //添加串口中断 
    estop.mode(PullUp);  //设置输入引脚模式  PullUp 上拉
    //spi.format(16, 0);
    //spi.frequency(1000000);
    //spi.reply(0x0);
    //cs.fall(&spi_isr);

    //can1.frequency(1000000);                     // set bit rate to 1Mbps
    //can1.attach(&rxISR1);                 // attach 'CAN receive-complete' interrupt handler
    can1.filter(CAN_ID<<21, 0xFFE00004, CANStandard, 0); // 设置can过滤 set up can filter
    //can2.frequency(1000000);                     // set bit rate to 1Mbps
    //can2.attach(&rxISR2);                 // attach 'CAN receive-complete' interrupt handler
    can2.filter(CAN_ID<<21, 0xFFE00004, CANStandard, 0); // 设置can过滤 set up can filter
		//标识符过滤器是用于接收的，发送的时候无需设置过滤器，根据发送端发送来的帧数据，
	  //通过标识符过滤器就可以设置仅接收需要接收的帧数据，有效降低CPU多余的处理时间。
	
    memset(&tx_buff, 0, TX_LEN * sizeof(uint16_t));  //初始化 spi 发送的数据tx_buff 
    memset(&spi_data, 0, sizeof(spi_data_t));        //初始化spi_data SPIne向upboard的
    memset(&spi_command,0,sizeof(spi_command_t));    //初始化spi_command upboard向SPine的
    
    
    NVIC_SetPriority(TIM5_IRQn, 1); //初始化TIM5
    //NVIC_SetPriority(CAN1_RX0_IRQn, 3);
    //NVIC_SetPriority(CAN2_RX0_IRQn, 3);
    
    printf("\n\r SPIne\n\r");
    //printf("%d\n\r", RX_ID << 18);
    //发送数据长度
    a1_can.len = 8;  //transmit 8 bytes
    a2_can.len = 8;  //transmit 8 bytes
    h1_can.len = 8;
    h2_can.len = 8;
    k1_can.len = 8;
    k2_can.len = 8;
		//接收数据长度
    rxMsg1.len = 6;  //receive 6 bytes
    rxMsg2.len = 6;  //receive 6 bytes
		//设置id 每根腿三个电机分别为123
    a1_can.id = 0x1;                        
    a2_can.id = 0x1;                 
    h1_can.id = 0x2;
    h2_can.id = 0x2;
    k1_can.id = 0x3;
    k2_can.id = 0x3;     
		//将初始化的驱动控制指令ax_can 放入can发送数据缓冲区 lx_control
    pack_cmd(&a1_can, l1_control.a); 
    pack_cmd(&a2_can, l2_control.a); 
    pack_cmd(&h1_can, l1_control.h); 
    pack_cmd(&h2_can, l2_control.h); 
    pack_cmd(&k1_can, l1_control.k); 
    pack_cmd(&k2_can, l2_control.k); 
		
//		//自定义ahk的data值
//		given_ahk();
		
    WriteAll();
		

    // SPI doesn't work if enabled while the CS pin is pulled low 
		// 如果在CS引脚被拉低时使能，则SPI不起作用
    // Wait for CS to not be low, then enable SPI
		// 等待CS不低，然后启用SPI
		
		//等待主机第一次拉高cs引脚，从而触发init_spi 初始化spi
    if(!spi_enabled){   
        while((spi_enabled==0) && (cs.read() ==0)){  
					//cs.read()读取引脚的输入，以0或1（int）表示，代表输入引脚状态的整数，逻辑0表示0，逻辑1表示1
					wait_us(10);
				}

        init_spi();
        spi_enabled = 1;
        }
		

    while(1) {			
        counter++;
        can2.read(rxMsg2);
        unpack_reply(rxMsg2, &l2_state);
        can1.read(rxMsg1);                    // read message into Rx message storage
        unpack_reply(rxMsg1, &l1_state);
        wait_us(10);
        }  
    }
    