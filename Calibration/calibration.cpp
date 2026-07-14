/// Calibration procedures for determining position sensor offset,   确定位置传感器偏移的校准程序，确定位置传感器偏移的校准程序
/// phase ordering, and position sensor linearization 相位排序和位置传感器线性化
///  

#include "calibration.h"
#include "foc.h"
#include "PreferenceWriter.h"
#include "user_config.h"
#include "motor_config.h"
#include "current_controller_config.h"

void order_phases(PositionSensor *ps, GPIOStruct *gpio, ControllerStruct *controller, PreferenceWriter *prefs){   
    
    ///Checks phase order, to ensure that positive Q current produces 检查相序，以确保产生正Q电流
    ///torque in the positive direction wrt the position sensor.  位置传感器的正向扭矩
    printf("\n\r Checking phase ordering\n\r");
	//设置一系列变量初始值 
    float theta_ref = 0;
    float theta_actual = 0;
    float v_d = V_CAL;     // V_CAL=0.15 将所有电压置于D轴上    Put all volts on the D-Axis 
    float v_q = 0.0f;
    float v_u, v_v, v_w = 0;
    float dtc_u, dtc_v, dtc_w = .5f;
    int sample_counter = 0;  //采样计数
    
    ///Set voltage angle to zero, wait for rotor position to settle 将电压角设置为零，等待转子位置稳定
    abc(theta_ref, v_d, v_q, &v_u, &v_v, &v_w);       //电压的dq0逆变换 带入上面设置的初始值 theta=0  d=0.15, q=0 求解此时的v_u, v_v, v_w   inverse dq0 transform on voltages 
    svm(1.0, v_u, v_v, v_w, &dtc_u, &dtc_v, &dtc_w);  //空间矢量调制： 将 abc() 得到的 u v w 带入， 重新计算出dtc_u, dtc_v, dtc_w   space vector modulation  
    for(int i = 0; i<20000; i++){
        TIM1->CCR3 = (PWM_ARR>>1)*(1.0f-dtc_u);       // 利用重新得到的 dtc_u, dtc_v, dtc_w 设定占空比Set duty cycles 
        TIM1->CCR2 = (PWM_ARR>>1)*(1.0f-dtc_v);
        TIM1->CCR1 = (PWM_ARR>>1)*(1.0f-dtc_w);
        wait_us(100);
        }
    //ps->ZeroPosition();
    ps->Sample(DT);  // 采样 DT =  0.000025f
    wait_us(1000);
    //float theta_start = ps->GetMechPositionFixed();     //get initial rotor position获取初始转子位置
    float theta_start; //起始角
		// I_SCALE = 0.02014160156f ADC总线电流    adcx_offset adc补偿值
    controller->i_b = I_SCALE*(float)(controller->adc2_raw - controller->adc2_offset);    //根据ADC读数计算b相电流      Calculate phase currents from ADC readings
    controller->i_c = I_SCALE*(float)(controller->adc1_raw - controller->adc1_offset);    //计算c相电流
    controller->i_a = -controller->i_b - controller->i_c;  //计算a相电流
    dq0(controller->theta_elec, controller->i_a, controller->i_b, controller->i_c, &controller->i_d, &controller->i_q);    // 电流dq0转换 求得 d q 值  dq0 transform on currents
    float current = sqrt(pow(controller->i_d, 2) + pow(controller->i_q, 2));   //计算电流  sqrt()-计算非负实数平方根    pow()-函数用来求x的y次幂，x、y及函数值都是double型
    printf("\n\rCurrent\n\r");
    printf("%f    %f   %f\n\r\n\r", controller->i_d, controller->i_q, current);
    /// Rotate voltage angle 旋转电压角  theta_ref = 0
    while(theta_ref < 4*PI){         //rotate for 2 electrical cycles 旋转2个电周期
        abc(theta_ref, v_d, v_q, &v_u, &v_v, &v_w);      //电压的dq0逆变换 求得 v_u, v_v, v_w     inverse dq0 transform on voltages   
        svm(1.0, v_u, v_v, v_w, &dtc_u, &dtc_v, &dtc_w); //空间矢量调制dtc_u, dtc_v, dtc_w        space vector modulation  
        wait_us(100);
        TIM1->CCR3 = (PWM_ARR>>1)*(1.0f-dtc_u);  //设置占空比  Set duty cycles 
        TIM1->CCR2 = (PWM_ARR>>1)*(1.0f-dtc_v);
        TIM1->CCR1 = (PWM_ARR>>1)*(1.0f-dtc_w);
       ps->Sample(DT);     //sample position sensor 位置传感器采样
       theta_actual = ps->GetMechPositionFixed();    //实际的theta角  GetMechPositionFixed = MechPosition + MechOffset
       if(theta_ref==0){theta_start = theta_actual;}  //如果 theta_ref = 0 开始转动时  起始角 = 实际角
       if(sample_counter > 200){   //采样计数200 一个循环
           sample_counter = 0 ;
        printf("%.4f   %.4f\n\r", theta_ref/(NPP), theta_actual);
        }
        sample_counter++;
       theta_ref += 0.001f; // 步进刻度0.001
        }
    float theta_end = ps->GetMechPositionFixed();  // 最终角度 = MechPosition + MechOffset
    int direction = (theta_end - theta_start)>0;   // 方向 = 终止角 - 初始角？？？？？？？？？？？？？？
    printf("Theta Start:   %f    Theta End:  %f\n\r", theta_start, theta_end);
    printf("Direction:  %d\n\r", direction);
    if(direction){printf("Phasing correct\n\r");} //方向非零 
    else if(!direction){printf("Phasing incorrect.  Swapping phases V and W\n\r");} //方向为0 交换V W
    PHASE_ORDER = direction; //相序 = 方向？？？？？？？？？？
    }
    
    
void calibrate(PositionSensor *ps, GPIOStruct *gpio, ControllerStruct *controller, PreferenceWriter *prefs){
    /// Measures the electrical angle offset of the position sensor 
    /// and (in the future) corrects nonlinearity due to position sensor eccentricity 
  	/// 测量位置传感器的电角度偏移，并且校正由于位置传感器偏移引起的误差 
    printf("Starting calibration procedure\n\r");
    float * error_f;
    float * error_b;
    int * lut;
    int * raw_f;
    int * raw_b;
    float * error;
    float * error_filt;
    
    const int n = 128*NPP;          // 128*极对数  每个机械旋转中要采样的位置数。出于过滤原因，是NPP的倍数（请参阅下文）number of positions to be sampled per mechanical rotation.  Multiple of NPP for filtering reasons (see later) 
    const int n2 = 40;              // 保持的采样之间的增量（用于平滑运动） increments between saved samples (for smoothing motion)  
    float delta = 2*PI*NPP/(n*n2);  // 采样之间的角度变化 = 2*pi*极对数/n*n2  change in angle between samples 
    error_f = new float[n]();       // 向前旋转的误差矢量 error vector rotating forwards  
    error_b = new float[n]();       // 向后旋转的误差矢量 error vector rotating backwards 
    const int  n_lut = 128;
    lut = new int[n_lut]();         // 开始之前,清除所有旧的查询表。clear any old lookup table before starting. 
    
    error = new float[n]();     //
    const int window = 128;
    error_filt = new float[n]();
    float cogging_current[window] = {0};  //齿槽电流??????????????
    
    ps->WriteLUT(lut);  // 将lut内容存储进offset_lut
    raw_f = new int[n]();
    raw_b = new int[n]();
    float theta_ref = 0;
    float theta_actual = 0;
    float v_d = V_CAL;      //V_CAL=0.15  在D轴上施加电压 Put volts on the D-Axis 
    float v_q = 0.0f;
    float v_u, v_v, v_w = 0;
    float dtc_u, dtc_v, dtc_w = .5f;
    
        
    ///Set voltage angle to zero, wait for rotor position to settle 将电压角设置为零，等待转子位置稳定
    abc(theta_ref, v_d, v_q, &v_u, &v_v, &v_w);       // 电压的dq0逆变换 带入参数theta_ref, v_d, v_q 求得 v_u, v_v, v_w    inverse dq0 transform on voltages 
    svm(1.0, v_u, v_v, v_w, &dtc_u, &dtc_v, &dtc_w);  // 空间矢量调制 带入abc()结果 求得dtc_u, dtc_v, dtc_w   space vector modulation 
    for(int i = 0; i<40000; i++){
        TIM1->CCR3 = (PWM_ARR>>1)*(1.0f-dtc_u);       // Set duty cycles 设定占空比
        if(PHASE_ORDER){                                   
            TIM1->CCR2 = (PWM_ARR>>1)*(1.0f-dtc_v);
            TIM1->CCR1 = (PWM_ARR>>1)*(1.0f-dtc_w);
            }
        else{
            TIM1->CCR1 = (PWM_ARR>>1)*(1.0f-dtc_v);
            TIM1->CCR2 = (PWM_ARR>>1)*(1.0f-dtc_w);
            }
        wait_us(100);
        }
    ps->Sample(DT); // ？？？？？？？？？？？  
    controller->i_b = I_SCALE*(float)(controller->adc2_raw - controller->adc2_offset);    // 计算b相电流 Calculate phase currents from ADC readings
    controller->i_c = I_SCALE*(float)(controller->adc1_raw - controller->adc1_offset);    // 计算c相电流
    controller->i_a = -controller->i_b - controller->i_c;   //计算a相电流
    dq0(controller->theta_elec, controller->i_a, controller->i_b, controller->i_c, &controller->i_d, &controller->i_q);    //dq0 transform on currents
    float current = sqrt(pow(controller->i_d, 2) + pow(controller->i_q, 2)); 
    printf(" Current Angle : Rotor Angle : Raw Encoder \n\r\n\r");   // 当前角度：转子角度：原始编码器值
    for(int i = 0; i<n; i++){       // rotate forwards 向前旋转
       for(int j = 0; j<n2; j++){   
        theta_ref += delta;
       abc(theta_ref, v_d, v_q, &v_u, &v_v, &v_w);       // inverse dq0 transform on voltages 电压的dq0逆变换
       svm(1.0, v_u, v_v, v_w, &dtc_u, &dtc_v, &dtc_w);  // space vector modulation 空间矢量调制
        TIM1->CCR3 = (PWM_ARR>>1)*(1.0f-dtc_u);
        if(PHASE_ORDER){                                 // Check phase ordering 检测相序
            TIM1->CCR2 = (PWM_ARR>>1)*(1.0f-dtc_v);      // Set duty cycles 设定占空比
            TIM1->CCR1 = (PWM_ARR>>1)*(1.0f-dtc_w);
            }
        else{
            TIM1->CCR1 = (PWM_ARR>>1)*(1.0f-dtc_v);
            TIM1->CCR2 = (PWM_ARR>>1)*(1.0f-dtc_w);
            }
            wait_us(100);
            ps->Sample(DT); 
        }
       ps->Sample(DT);
       theta_actual = ps->GetMechPositionFixed();  //实际theta =  MechPosition + MechOffset
       error_f[i] = theta_ref/NPP - theta_actual;  //记录向前旋转的误差矢量  
       raw_f[i] = ps->GetRawPosition();
        printf("%.4f   %.4f    %d\n\r", theta_ref/(NPP), theta_actual, raw_f[i]);  // 当前角度：转子角度：原始编码器
       //theta_ref += delta;
        }
    
    for(int i = 0; i<n; i++){                                                   // rotate backwards 向后旋转
       for(int j = 0; j<n2; j++){
       theta_ref -= delta;
       abc(theta_ref, v_d, v_q, &v_u, &v_v, &v_w);                              // inverse dq0 transform on voltages 电压的dq0逆变换
       svm(1.0, v_u, v_v, v_w, &dtc_u, &dtc_v, &dtc_w);                         // space vector modulation 空间矢量调制
        TIM1->CCR3 = (PWM_ARR>>1)*(1.0f-dtc_u);
        if(PHASE_ORDER){
            TIM1->CCR2 = (PWM_ARR>>1)*(1.0f-dtc_v);
            TIM1->CCR1 = (PWM_ARR>>1)*(1.0f-dtc_w);
            }
        else{
            TIM1->CCR1 = (PWM_ARR>>1)*(1.0f-dtc_v);
            TIM1->CCR2 = (PWM_ARR>>1)*(1.0f-dtc_w);
            }
            wait_us(100);
            ps->Sample(DT);
        }
       ps->Sample(DT);                              // sample position sensor  位置传感器采样
       theta_actual = ps->GetMechPositionFixed();   // get mechanical position 获得机械位置
       error_b[i] = theta_ref/NPP - theta_actual;
       raw_b[i] = ps->GetRawPosition();
       printf("%.4f   %.4f    %d\n\r", theta_ref/(NPP), theta_actual, raw_b[i]);
       //theta_ref -= delta;
        }    
        
        float offset = 0;                                  
        for(int i = 0; i<n; i++){
            offset += (error_f[i] + error_b[n-1-i])/(2.0f*n);   // calclate average position sensor offset 计算平均位置传感器偏移
            }
        offset = fmod(offset*NPP, 2*PI); // convert mechanical angle to electrical angle 将机械角转换为电角 fmod求x/y的余数
        
            
        ps->SetElecOffset(offset);    // Set position sensor offset 设定位置传感器偏移
        __float_reg[0] = offset;
        E_OFFSET = offset;
        
        /// Perform filtering to linearize position sensor eccentricity                    执行滤波以线性化位置传感器的误差率
        /// FIR n-sample average, where n = number of samples in one electrical cycle      FIR n个采样平均值，其中n =一个电周期中的样本数
        /// This filter has zero gain at electrical frequency and all integer multiples    该滤波器的电气频率增益为零，并且是整数倍
        /// So cogging effects should be completely filtered out.                          因此，齿槽效应应被完全滤除。
        
        
        float mean = 0;
        for (int i = 0; i<n; i++){              //Average the forward and back directions 平均前后方向
            error[i] = 0.5f*(error_f[i] + error_b[n-i-1]);
            }
        for (int i = 0; i<n; i++){
            for(int j = 0; j<window; j++){
                int ind = -window/2 + j + i;       // Indexes from -window/2 to + window/2   从-window / 2到+ window / 2的索引
                if(ind<0){
                    ind += n;}                     // Moving average wraps around 移动平均线
                else if(ind > n-1) {
                    ind -= n;}
                error_filt[i] += error[ind]/(float)window;
                }
            if(i<window){
                cogging_current[i] = current*sinf((error[i] - error_filt[i])*NPP);
                }
            //printf("%.4f   %4f    %.4f   %.4f\n\r", error[i], error_filt[i], error_f[i], error_b[i]);
            mean += error_filt[i]/n;
            }
        int raw_offset = (raw_f[0] + raw_b[n-1])/2;    //Insensitive to errors in this direction, so 2 points is plenty 对这个方向的错误不敏感，所以2分就足够了
        
        
        printf("\n\r Encoder non-linearity compensation table\n\r");
        printf(" Sample Number : Lookup Index : Lookup Value\n\r\n\r");
        for (int i = 0; i<n_lut; i++){      // build lookup table  建立误差查询表
            int ind = (raw_offset>>7) + i;
            if(ind > (n_lut-1)){ 
                ind -= n_lut;
                }
            lut[ind] = (int) ((error_filt[i*NPP] - mean)*(float)(ps->GetCPR())/(2.0f*PI)); //对原始值的补偿
            printf("%d   %d   %d \n\r", i, ind, lut[ind]);
            wait(.001);
            }
            
        ps->WriteLUT(lut);                                                            // write lookup table to position sensor object 将查找表写入位置传感器对象
        //memcpy(controller->cogging, cogging_current, sizeof(controller->cogging));  // compensation doesn't actually work yet.... 补偿实际上尚未奏效。
        memcpy(&ENCODER_LUT, lut, sizeof(lut));                                       // copy the lookup table to the flash array 将查找表复制到闪存阵列
        printf("\n\rEncoder Electrical Offset (rad) %f\n\r",  offset);
        
        if (!prefs->ready()) prefs->open();
        prefs->flush();      // write offset and lookup table to flash 将偏移量和查找表写入闪存
        prefs->close();
        
        delete[] error_f;    // gotta free up that ram  释放 
        delete[] error_b;
        delete[] lut;
        delete[] raw_f;
        delete[] raw_b;

    }
