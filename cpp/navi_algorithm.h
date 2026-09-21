
#ifndef ALGORITHM_H
#define ALGORITHM_H

typedef int bool_t;
/*组合导航算法程序版本*/
#define NAVI_VERSION				10005  // 1.00.05

/**
* 自对准过程中需要用到当地的纬度
* nodefine：自动计算，纬度可以根据惯组数据粗略计算出来
* define： 外部装订，在粗对准之前将当地纬度放在 NAVI_INPUT->Avp0[6] 中
*/
#define lat_is_available_in_alignment

/**
* 选择组合导航量测模式
* ONLY_POS：只使用卫星导航接收机位置作为量测
* ONLY_VEL：只会用卫星导航接收机速度作为量测
* VEL_AND_POS：使用卫星导航接收机的速度和位置作为量测
*/
//#define ONLY_POS
//#define ONLY_VEL
#define VEL_AND_POS

/*中南碰撞速度采集项目*/
//#define ZNPZ

/**
* @常量定义及介绍：
* 1.常用常量---主要为一些数学常数和地球参数，后续无需修改
* 2.组合导航相关常量---若陀螺加表的硬件指标、卫星导航接收机的硬件指标发生变化，这些参数需要修改
* 3.弹道相关数值---根据载体的类型不同调整参数，此部分参数牵扯到有效性判断相关阈值的计算
* 比如：若弹道的最大加速度或者飞行时间变了，那么在相同的姿态误差情况下惯性导航的最大速度误差和位置误差自然也会发生变化
* 4.有效性判断相关阈值---酌情调整（自适应修正参数还在尝试阶段）
* 5.精对准相关常量---与精对准kalman滤波相关的量，可酌情调整
*/
/*常用常量---主要为一些数学常数和CGCS2000系地球参数，后续无需修改*/
#define NAVI_PI                     (3.14159265358973)				            /*3.14159265358973*/
#define NAVI_G0	                    (9.7803267714)					            /*9.7803267714*/
#define NAVI_G0_BIAS				(0.02059749)								/*重力加速度常值补偿(相对6dof)*/
#define NAVI_RtoD                   (180.0 / NAVI_PI)				            /*57.2957795130835*/
#define NAVI_DtoR                   (1.0 / NAVI_RtoD)				            /*0.0174532925199429*/
#define NAVI_DEG_PER_HOUR			(NAVI_DtoR / 3600.0)						/*度每小时换算成标准单位的因数*/
#define MAVI_MILLI_G0				(1.0E-3 * NAVI_G0)							/*毫g换算成标准单位*/
#define NAVI_ETH_WIE                (7.292115E-5)					            /*地球自转角速度（CGCS2000）*/
#define NAVI_MIN                    (1.0E-40)						            /*极小值*/
#define NAVI_MAX                    (1.0E+40)						            /*极大值*/
#define NAVI_GLVF                   (1.0 / 298.257222101)			            /*地球扁率*/
#define NAVI_GLVRE                  (6378137.0)						            /*长半轴*/
#define NAVI_GLVR_AVG               (6371004.0)									/*地球平均半径*/
#define NAVI_GLVE2                  (2.0 * NAVI_GLVF - NAVI_GLVF * NAVI_GLVF)	/*偏心率的平方*/
#define NAVI_MAX_Cbn				(0.999)
/*组合导航相关常量---若陀螺加表的硬件指标、卫星导航接收机的硬件指标发生变化，这些参数需要修改*/		  	        
#define NAVI_KF_DX                  (15)							/*组合导航状态向量维度，[姿态误差，速度误差，位置误差，陀螺零漂误差，加表零偏误差]*/
#ifdef ONLY_POS
#define NAVI_KF_DZ                  (3)								/*组合导航量测向量维度，位置量测*/
#endif
#ifdef ONLY_VEL
#define NAVI_KF_DZ                  (3)								/*组合导航量测向量维度，速度量测*/
#endif
#ifdef VEL_AND_POS
#define NAVI_KF_DZ                  (6)								/*组合导航量测向量维度，速度+位置量测*/
#endif
#define NAVI_KF_DA                  (3.0 * NAVI_DtoR)				/*纯惯性导航的情况下，结合具体导航任务分析得出的姿态误差最大值，用于卡尔曼滤波矩阵初始化以及姿态修正量限幅*/
#define NAVI_KF_DV                  (0.5)							/*卫星导航接收机的速度均方根误差RMSE，也可以认为是噪声标准差*/
#define NAVI_KF_DP                  (10.0)							/*卫星导航接收机的位置均方根误差RMSE，也可以认为是噪声标准差*/
#define NAVI_KF_EB                  (0.5 / 3600.0 * NAVI_DtoR)	    /*惯组陀螺的最大零偏，陀螺零偏稳定性：3σ*/
#define NAVI_KF_DB                  (1.0 * 1.0e-3 * NAVI_G0)		/*惯组加表的最大零偏，加表零偏稳定性：3σ*/
#define NAVI_KF_WEB                 (10.0 / 60.0 * NAVI_DtoR)		/*惯组陀螺的?量化噪声，角度随机游走*/
#define NAVI_KF_WDB                 (50.0 * 1.0e-6 * NAVI_G0)		/*惯组加表的?量化噪声，速度随机游走*/
#define NAVI_SCALE_LATLON           (NAVI_GLVR_AVG)				    /*组合导航卡尔曼滤波状态向量中纬度误差和经度误差的系数，防止求逆出现极小极大值*/
/*弹道相关数值---根据载体的类型不同调整参数，此部分参数牵扯到有效性判断相关阈值的计算*/
#define Trj_Acc_Max					(150.0)							/*弹道最大加速度，m/s2*/
#define Trj_Acc_Time				(20.0)							/*弹道加速时间（动力段时间），sec*/
#define Trj_Total_Time				(150.0)							/*飞行总时长，sec*/
#define Trj_Att_Err_Max_Level		(0.1 * NAVI_DtoR)				/*水平姿态最大误差，可认为是俯仰角和滚转角的合成角*/
#define Trj_Att_Err_Max_Azi			(2.0 * NAVI_DtoR)				/*航向姿态最大误差*/
#define Trj_Att_Err_Total			(Trj_Att_Err_Max_Level + Trj_Att_Err_Max_Azi + NAVI_KF_EB * Trj_Total_Time)	/*姿态最大误差*/
#define Trj_Acc_Err_Max				(Trj_Acc_Max * sin(Trj_Att_Err_Max_Level + Trj_Att_Err_Max_Azi))			/*加速度最大误差*/
#define Trj_Vel_Err_Max				(66)							//(Trj_Acc_Err_Max * Trj_Acc_Time)/*惯性导航最大速度误差*/
#define Trj_Pos_Err_Max				(6762)							//(0.5 * Trj_Acc_Err_Max * Trj_Acc_Time * Trj_Acc_Time + Trj_Vel_Err_Max * (Trj_Total_Time - Trj_Acc_Time))/*惯性导航最大位置误差*/
#define Trj_Vel_Delta_Err_Max		(4.43)	    					/*组合周期内惯性导航最大速度增量误差*/
#define Trj_Pos_Delta_Err_Max		(87.0)	    					/*组合周期内惯性导航最大位置增量误差*/
/*有效性判断相关阈值---酌情调整（自适应修正参数还在尝试阶段）*/
#define ST_IMU_OMG                  (510.0 * NAVI_DtoR)								      /*惯组角速度上限-根据陀螺指标确定，rad/s*/
#define ST_IMU_ACC                  (50.0 * NAVI_G0)								      /*加速度上限-根据加速度计指标确定, m/s2*/
#define SINS_COEF_FB                (0.91)											      /*组合导航卡尔曼滤波修正系数，组合导航产生修正量为Xk,反馈给惯性导航的量为（SINS_COEF_FB * Xk）*/
#define NAVI_GNSS_LONG_TERM_CNT		(5)												      /*超过该次数就是长时无效*/
#define NAVI_DOP_TH                 (6.0)											      /*卫星导航数据有效性判断---DOP值下限*/
#define NAVI_SATNUM_TH              (5)												      /*卫星导航数据有效性判断---可用星下限*/
#define NAVI_EFF_FULL_VEL           (Trj_Vel_Err_Max)								      /*卫星导航数据有效性判断---速度全量差值（差值指的是指惯性导航和卫星导航的差值）上限*/
#define NAVI_EFF_FULL_POS           (Trj_Pos_Err_Max)								      /*卫星导航数据有效性判断---位置全量差值上限*/
#define NAVI_EFF_DELTA_VEL          (Trj_Vel_Delta_Err_Max)							      /*卫星导航数据有效性判断---前后两拍速度增量差值差值上限*/
#define NAVI_EFF_DELTA_POS          (Trj_Pos_Delta_Err_Max)							      /*卫星导航数据有效性判断---前后两拍位置增量差值差值上限*/
#define NAVI_ATT_FIX_LIM		    (3.0 * NAVI_DtoR)
#define NAVI_VEL_FIX_LIM		    (5.0)
#define NAVI_POS_FIX_LIM		    (100.0)
#define NAVI_KF_Rk_to_Qk			(0.0005)                                               /*表示系统噪声是量测噪声的多少倍*/
#define NAVI_SCALE_XkLIM            (50.0)											       /*修正量阈值放大系数，针对组合导航修正量进行限幅（上限），15维修正量 = NAVI_SCALE_XkLIM * [NAVI_KF_DA, NAVI_KF_DV, NAVI_KF_DP, NAVI_KF_EB, NAVI_KF_DB]*/
#define NAVI_SCALE_PxxLIM           (1000.0)										       /*方差同样进行限幅(此处为上限)，上限阈值放大系数*/
#define NAVI_MIN_Pxx_Att            (1.0e-40)			                                   /*协方差下限---姿态方差限幅值*/
#define NAVI_MIN_Pxx_Vel	        (1.0e-40)									           /*协方差下限---速度方差限幅值*/
#define NAVI_MIN_Pxx_Pos	        (1.0e-40)										       /*协方差下限---位置方差限幅值*/
#define NAVI_MIN_Pxx_EB		        (1.0e-40)											   /*协方差下限---陀螺方差零漂限幅值*/
#define NAVI_MIN_Pxx_DB		        (1.0e-40)			                                   /*协方差下限---加表方差零偏限幅值*/
#define NAVI_Att_Fix_Acc_MIN        (4.0 * NAVI_G0)									       /*自适应修正模式中，开启姿态修正的加速度开关（暂定）*/
#define NAVI_Att_EB_DB_Fix_Acc_MIN  (8.0 * NAVI_G0)									       /*自适应修正模式中，开启姿态及零偏修正的加速度开关（暂定）*/
#define NAVI_ONLY_TIMEUPDATA_L	    (5.0)											       /*sec，只进行时间更新的时间上限，超过此时间就重启，避免方差矩阵过分发散*/
#define NAVI_ONLY_TIMEUPDATA_R	    (10.0)											       /*sec，只进行时间更新的时间上限，超过此时间就重启，避免方差矩阵过分发散*/
#define NAVI_RESET_TIME				(50.0)											       /*sec，量测更新稳定时，为了提高卡尔曼滤波的动态敏感性，设定的重启卡尔曼滤波的时间间隔*/
#define NAVI_RESET_VEL				(1.0)											       /*m/s，当速度少于该值时，重启卡尔曼滤波器，增强动态稳定性*/
#define NAVI_COVER_STEPS			(20)

/*高精度惯组精对准相关常量*/
#define ALIG_DX						(7)												       /*精对准状态向量维度*/
#define ALIG_DZ						(2)												       /*精对准量测向量维度---水平速度*/
#define ALIG_SINS_CNT				(1)                                                    /*精对准卡尔曼滤波的离散步长，惯性导航次数表示*/
#define ALIG_KF_VELMEA_XY			(0.5)											       /*精对准速度量测噪声(该参数决定对准过程中姿态曲线的平滑性，数值越大越平滑)*/
#define ALIG_KF_Rk_to_Qk			(0.0005)                                               /*表示系统噪声是量测噪声的多少倍，决定了对准过程的收敛速度，值越小收敛越快*/
#define ALIG_COEF_FB				(0.91)											       /*姿态反馈修正系数，同组合导航修正系数*/
#define ALIG_Pxx_PHI_EN				(NAVI_KF_DA * NAVI_KF_DA)				               /*粗对准的水平姿态误差，用于滤波方差矩阵初值设置*/
#define ALIG_Pxx_PHI_U				(NAVI_KF_DA * NAVI_KF_DA)	                           /*粗对准的方位姿态误差，用于滤波方差矩阵初值设置*/
#define ALIG_Pxx_VEL_EN				(NAVI_KF_DV * NAVI_KF_DV)						       /*速度误差，用于滤波方差矩阵初值设置*/
#define ALIG_Pxx_EB					(NAVI_KF_WEB * NAVI_KF_WEB)						       /*陀螺零偏，用于滤波方差矩阵初值设置*/
#define ALIG_Pxx_MIN_PHI_EN			(0.002 * NAVI_DtoR * 0.002 * NAVI_DtoR)			       /*协方差下限---东向北向姿态估计误差方差下限*/
#define ALIG_Pxx_MIN_PHI_U			(3.0 * NAVI_DtoR * 3.0 * NAVI_DtoR)				       /*协方差下限---天向姿态误估计差方差下限*/
#define ALIG_Pxx_MIN_VEL_EN			(0.0002 * 0.0002)								       /*协方差下限---东向北向速度估计误差方差下限*/
#define ALIG_Pxx_MIN_EB_N			(1.8e-6 * 1.8e-6)								       /*协方差下限---北向等效陀螺零漂估计误差方差下限*/
#define ALIG_Pxx_MIN_EB_U			(4.0e-4 * 4.0e-4)						               /*协方差下限---天向向等效陀螺零漂估计误差方差下限*/

#ifdef ZNPZ_INS
#define ALIG_END_CNT				(3)
#endif // ZNPZ

/*针对低精度惯组的不水平度kalman滤波计算法对应的相关常量*/
#define LVL_DX					   (6)									/*精对准状态向量维度*/
#define LVL_DZ					   (2)									/*精对准量测向量维度---水平速度*/
#define LVL_MEAN_DURATION		   (10)
#define LVL_KF_DA				   (3.0 * NAVI_DtoR)
#define LVL_KF_DV				   (0.5)
#define LVL_KF_VELMEA_XY		   (0.5)								/*精对准速度量测噪声(该参数决定对准过程中姿态曲线的平滑性，数值越大越平滑)*/
#define LVL_KF_Rk_to_Qk		       (0.005)                              /*表示系统噪声是量测噪声的多少倍，决定了对准过程的收敛速度，值越小收敛越快*/
#define LVL_COEF_FB			       (0.91)								/*姿态反馈修正系数，同组合导航修正系数*/
#define LVL_KF_EB                  (30000.0 / 3600.0 * NAVI_DtoR)		/*陀螺的最大零偏*/
#define LVL_KF_WEB                 (70.0 / 3600.0 * NAVI_DtoR)		    /*陀螺量化噪声，表现为角度随机游走*/
#define LVL_Qk_PHI_EN			   (10.0*LVL_KF_WEB * LVL_KF_WEB)
#define LVL_Qk_EB_EN			   (0.1*LVL_KF_WEB * LVL_KF_WEB)
#define LVL_Pxx_PHI_EN			   (LVL_KF_DA * LVL_KF_DA)				/*粗对准的水平姿态误差，用于滤波方差矩阵初值设置*/
#define LVL_Pxx_VEL_EN			   (LVL_KF_DV * LVL_KF_DV)				/*速度误差，用于滤波方差矩阵初值设置*/
#define LVL_Pxx_EB				   (LVL_KF_EB * LVL_KF_EB * 50.0)		/*陀螺零偏，用于滤波方差矩阵初值设置*/
#define LVL_Pxx_MIN_PHI_EN		   (1E-40)			                    /*协方差下限---东向北向姿态估计误差方差下限*/
#define LVL_Pxx_MIN_VEL_EN		   (1E-40)								/*协方差下限---东向北向速度估计误差方差下限*/
#define LVL_Pxx_MIN_EB_EN		   (1.28E-4)						    /*协方差下限---北向等效陀螺零漂估计误差方差下限*/
#define LVL_ZUPT_TESTING_K		   (3.0)
#define LVL_ZUPT_TESTING_T         (5)

/*传递对准相关常量*/
#define TA_DX                       (15)
#define TA_DZ                       (4)
#define TA_PHI_EN				    (5.0 * NAVI_DtoR)
#define TA_PHI_U				    (10.0 * NAVI_DtoR)
#define TA_VEL_ERROR				(2.0)
#define TA_DB						(NAVI_KF_DB * NAVI_KF_DB)
#define TA_EB						(NAVI_KF_EB * NAVI_KF_EB)
#define TA_INSTALL_ERROR			(2.0 * NAVI_DtoR)

/**
* @结构体介绍
*/
typedef struct _INITPARAMS			            INITPARAMS;			               /*初始化参数封装结构体*/
typedef struct _INTERNAL			            INTERNAL;			               /*组合导航输入结构体*/
typedef struct _NAVI_INPUT			            NAVI_INPUT;			               /*组合导航输出结构体*/
typedef struct _NAVI_OUTPUT			            NAVI_OUTPUT;		               /*组合导航衍生变量结构体*/
typedef struct _SINS_DATA			            SINS_DATA;			               /*惯性导航相关数据结构体*/
typedef struct _KALMANFILTER_NAVI               KALMANFILTER_NAVI;                 /*组合导航卡尔曼滤波结构体*/
typedef struct _KALMANFILTER_ALIG               KALMANFILTER_ALIG;                 /*精对准卡尔曼滤波结构体*/
typedef struct _KALMANFILTER_LVL                KALMANFILTER_LVL;			       /*不水平度计算卡尔曼滤波结构体*/
typedef struct _KALMANFILTER_TRANSFER_ALIG      KALMANFILTER_TRANSFER_ALIG;        /*传递对准卡尔曼滤波结构体*/
typedef struct _IMU_DATA			            IMU_DATA;			               /*惯组数据结构体*/
typedef struct _GNSS_DATA			            GNSS_DATA;			               /*卫星导航数据结构体*/
typedef struct _N_SYS				            N_SYS;                             /*导航坐标系姿态矩阵及速度位置*/
typedef struct _G_SYS				            G_SYS;                             /*发射坐标系姿态矩阵及速度位置*/
typedef struct _E_SYS				            E_SYS;                             /*地心坐标系姿态矩阵及速度位置*/
typedef struct _A_SYS				            A_SYS;                             /*发射惯性系姿态矩阵及速度位置*/
typedef struct _ATT_MISSILE                     ATT_MISSILE;		               /*其他常用转换矩阵及欧拉角姿态描述*/
typedef struct _EARTH		                    EARTH;		                       /*随导弹速度位置实时变化的地球模型相关参数*/
typedef struct _NAVITOFLYCTRL                   NAVITOFLYCTRL;                     /*导航给飞控的接口*/
typedef struct _MASTER_DATA			            MASTER_DATA;					   /*传递对准主惯导数据*/

/**
* @简介：初始对准模式定义
* @说明：
*/
typedef enum _ALIGN_MODE
{
	ALLEXT_ONE = 1,					/*三个姿态角全部外部装订*/
	PSIEXT_TWO = 2,					/*只有航向角外部装订，俯仰角和滚转角通过不水平度计算*/
	CROASE_THR = 3,					/*不需要外部装订姿态角，只进行粗对准，且粗对准无需装订当地纬度*/
	CRSFIN_FOU = 4,					/*不需要外部装订姿态角，粗对准后紧接着进行精对准*/
	FINE_FIV = 5,					/*外部装订姿态角后在进行精对准*/
	TRANSFER_SIX = 6
}ALIGN_MODE;

/**
* @简介：外来惯组数据模式定义
* @说明：不论什么坐标系通通转换为右前上
*/
typedef enum _IMU_DATA_MODE
{
	/*适应不同的惯组坐标系*/
	FUR_ONR = 1,					/*[0]-前, [1]-上, [2]-右*/
	RFU_TWO = 2,					/*[0]-右, [1]-前, [2]-上*/
	FRD_THR = 3,					/*[0]-前, [1]-右, [2]-下*/

	/*适应跑车试验X朝上的情况*/
	UBR_FOU = 4,					/*[0]-上, [1]-后, [2]-右*/
	/*三合一设备惯组坐标系*/
	DFR_FIV = 5
}IMU_DATA_MODE;

/**
* @简介：组合导航修正模式定义
* @说明：不同的场景需要修正的参数也不同，比如：大过载环境下适合进行姿态修正
*/
typedef enum _FIX_MODE
{
	VP_ONE = 1,			  /*修正速度，位置*/
	AVP_TWO = 2,		  /*修正姿态，速度，位置（推荐使用，本导航程序会输出两套姿态，一套是进行组合导航修正的，另一套是没有进行修正的（专为飞控提供）），
							姿态修正的好处是产生的位置速度修正量会小很多，从这个角度看组合导航的输出会稳定很多*/
	AVPED_THR = 3,		  /*修正姿态，速度，位置，陀螺零漂，加表零偏*/
	AVP_Adaptive_FOU = 4  /*阈值触发修正（方案不成熟，不推荐）：大过载环境（>5.0g）下修姿态,（>10.0g）下修姿态及零偏，其他情况只修位置，速度*/
}FIX_MODE;

/**
* @简介：
* @说明：
*/
typedef enum _GPS_DATA_MODE
{
	ENU_ONE = 1,
	ECEF_TWO = 2,
	PXYZ_VENU = 3,
	BLH_VXYZ = 4
}GPS_DATA_MODE;

/**
* @简介：
* @说明：
*/
typedef enum _PULSE_DATA_TRIGGER_MODE
{
	EXTERNEL_ONE = 1,
	INTERNEL_TWO = 2
}PULSE_DATA_TRIGGER_MODE;

/**
* @简介：射前导航模式定义
* @说明：有时射前导航需要计算姿态……
*/
typedef enum _PRE_LAUNCH_MODE
{
	SINSATT_ONE = 1,/*只更新姿态*/
	SINSAVP_TWO = 2 /*更新*/
}PRE_LAUNCH_MODE;

/**
* @简介：惯组姿态的多子样算法类型定义
* @说明：提高采样频率后，可以考虑多子样算法
*/
typedef enum _SINS_MTSAM_MODE
{
	SINGLE_ONE = 1,
	DOUBLE_TWO = 2,
	TRIPLE_THR = 3
}SINS_MTSAM_MODE;

/**
* @简介：导航阶段控制符定义
* @说明：与NAVI_STATE类型的返回值形成对应
*/
typedef enum _NAVI_PHASE_COMMAND
{
	STANDBY_ZER = 0,		/*指令-待命---回令-STAERROR*/
	ALIGNMENT_ONE = 1,		/*指令-精对准开关---对准过程中回令-ALIGNMENT_ING，对准完成后回令-ALIGNMENT_END*/
	PRESINS_TWO = 2,		/*指令-射前导航开关---回令-PRESINS_ING*/
	SINS_THR = 3,			/*指令-惯性导航开关---回令-SINS_ING*/
	INAV_FOU = 4			/*指令-组合导航开关---回令-INAV_ING*/
}NAVI_PHASE_COMMAND;

/**
* @简介：导航阶段回令定义（函数返回值）
* @说明：STAERROR：导航程序没进入任何阶段，第一拍惯组数据就超过量程，结构体指针为空，惯组数据标志位为0，初始化未完成，未进行初始对准但是却运行到惯性导航和组合导航
*/
typedef enum _NAVI_PHASE_RESPONSE
{
	STAERROR = 0,			/*导航状态错误*/
	ALIGNMENT_ING = 1,		/*对准正在进行*/
	ALIGNMENT_END = 2,		/*对准完成*/
	PRESINS_ING = 3,		/*射前导航正在进行*/
	SINS_ING = 5,			/*惯性导航正在进行*/
	INAV_ING = 6,			/*组合导航正在进行*/
	WAITTING_MASTER = 7,    /*等待主惯导数据*/
	PRECISION_KEEPING = 8   /*精度保持*/
}NAVI_PHASE_RESPONSE;

typedef enum _NAVI_ERROR_CODE
{
	INI_FAILURE					= 0xFF,	 /*初始化失败*/
	INIT_FINISHED               = 0x00,  /*初始化完成*/
	ALIGNMENT_PROCESSING        = 0x01,  /*初始对准*/
	PRE_LAUNCH_PROCESSING       = 0x02,  /*射前导航*/
	SINS_PROCESSING             = 0x03,  /*惯性导航*/
	SINS_GNSS_PROCESSING        = 0x04,  /*组合导航*/
	SINS_GNSS_CONVERGENT        = 0x05,  /*组合收敛*/
	SINS_GNSS_DIVERGENT         = 0x06,  /*组合发散*/
	MATRIX_SINGULAR             = 0x07,  /*矩阵不可逆*/
	GPS_SHORT_TERM_LOSS         = 0x08,  /*短时无效*/
	GPS_LONG_TERM_LOSS          = 0x09,  /*长时无效*/
	SINS_GPS_RESET              = 0x0A,  /*重新组合*/
	PULSE_CYCLE_UNDER_FRE       = 0x0B,  /*外频标模式-接收机脉冲频率过低*/
	DATA_CYCLE_UNDER_FRE        = 0x0C,  /*外频标模式-接收机数据频率过低*/
	PULSE_DATA_CYCLE_UNDER_FRE  = 0x0D,  /*外频标模式-脉冲及数据频率均过低*/
	PULSE_CYCLE_OVER_FRE        = 0x0E,  /*外频标模式-脉冲频率过高*/
	DATA_CYCLE_OVER_FRE         = 0x0F,  /*外频标模式-数据频率过高*/
	PULSE_DATA_CYCLE_OVER_FRE   = 0x10,  /*外频标模式-脉冲及数据频率均过高*/
	LCT_CYCLE_UNDER_FRE         = 0x11,  /*内频标模式-定位标志频率过低*/
	LCT_CYCLE_OVER_FRE          = 0x12,  /*内频标模式-定位标志频率过高*/
	SINS_RESET                  = 0x13	 /*惯导重置*/
	//TIME_ONLY_HOT_RESET		= 0x14   /*长时无效-热重启*/
	//TIME_ONLY_COLD_RESET		= 0x15   /*长时无效-冷重启*/
	//ATT_ERROR_CONVERGENT      = 0x16   /*姿态误差收敛*/
	//VEL_ERROR_CONVERGENT      = 0x17   /*速度误差收敛*/
	//POS_ERROR_CONVERGENT      = 0x18   /*位置误差收敛*/
	//DB_ERROR_CONVERGENT       = 0x19   /*加表零偏收敛*/
	//EB_ERROR_CONVERGENT       = 0x1A   /*陀螺零偏收敛*/

}NAVI_ERROR_CODE;

/**
* @简介：惯性导航相关衍生数据结构体
* @说明：
*/
struct _SINS_DATA
{
	bool_t IsInitial;
	bool_t Coarseflg;
	bool_t Fineflg;
	bool_t SINS_First_flg;
	bool_t CA_Half_flg;
#ifdef ZNPZ_INS
	unsigned char align_ending_cnt;
	double IMUData_Accumlator[6];
#endif
	unsigned int Num;
	unsigned int Num_SINS;
	unsigned int DurNum_CA;
	unsigned int CA_Half_Num;
	unsigned int DurNum_FA;
	unsigned int Freq_IMU;
	double nts;
	double OmgXYZ[3];
	double AccXYZ[3];
	double Att_CA[3];
	double Qnb_CA[4];
	double Cnb_CA[9];
	double Cbn_CA[9];
	double Att_FA[3];
	double Qnb_FA[4];
	double Cnb_FA[9];
	double Cbn_FA[9];
	double mean_omg_CA[3];
	double mean_acc_CA[3];
	double mean_omg2_CA[3];
	double mean_acc2_CA[3];
	double sigma_omg_CA[3];
	double sigma_acc_CA[3];
	double dOmgXYZ[3];
	double dAccXYZ[3];
	double phim_last[3];
	double dvbm_last[3];
	double phim[3];
	double dvbm[3];
	double mean_phim_CA[3];
	double mean_dvbm_CA[3];
	double Inseb[3];
	double Insdb[3];
	double Att[3];
	double Pos_ib_mid_CA[3];
	double Pos_ib_end_CA[3];
	double qibb_CA[4];
	double Vib_CA[3];
	double Venu_latest[3];
	double Venu[3];
	double Vel;
	double Lat;
	double Lon;
	double Alt;
	double sfn[3];
	double Acc_n[3];
	double Gravity_n[3];
	double Qnb[4];
	double Cnb[9];
	double Cbn[9];
	/*给飞控的姿态数据，不进行组合导航修正*/
	double Att_no_fix[3];
	double Qnb_no_fix[4];
	double Cnb_no_fix[9];
	double Cbn_no_fix[9];

	/*组合导航修正量*/
	double kf_fixed_avp[9];
};

/**
* @简介：组合导航卡尔曼滤波相关数据结构体
* @说明：
*/
struct _KALMANFILTER_NAVI
{
	bool_t Mea_flg;
	bool_t Inv_flg;
	bool_t STR_flg;
	bool_t FdBk_flg;
	bool_t Cover_flg;
	bool_t Continuous_Pulseflg;
	bool_t Continuous_Dataflg;
	bool_t Effective_flg[3];
	bool_t Pxx_state[NAVI_KF_DX];
	bool_t kalman_gap_reset_flg;
	bool_t clock_abnormal;
	bool_t reset_dynamic;
	bool_t resrt_outside_done;
	NAVI_ERROR_CODE Error_Code;
	unsigned char Xk_abnormalCnt;
	unsigned char Pxx_abnormalCnt;
	unsigned char GPSData_abnormalCnt;
	unsigned char cover_steps_cnt;
	unsigned int Pulse_Cycle_Count;
	unsigned int Data_Cycle_Count;
	unsigned int LCT_Flg_Cycle_Count;
	unsigned int Pulse_Cnt;
	unsigned int Data_Cnt;
	unsigned int LCT_Cnt;
	unsigned int Kalman_continuous_Cnt;
	unsigned int Kalman_total_Cnt;
	unsigned int tucnt;
	unsigned int mucnt;
	double level_arm_reciver[3];
	double Vel_b_level_arm_reciver[3];
	double ntstu;
	double ntsmu;
	double kalman_gapping_time;
	double Xk[NAVI_KF_DX];
	double Xk_latest[NAVI_KF_DX];
	double Pxx_Diag_Ini[NAVI_KF_DX];
	double Pxx[NAVI_KF_DX * NAVI_KF_DX];
	double Pxx_latest[NAVI_KF_DX * NAVI_KF_DX];
	double Pxx_min[NAVI_KF_DX];
	double Pxx_max[NAVI_KF_DX];
	double Ft[NAVI_KF_DX * NAVI_KF_DX];
	double Qk[NAVI_KF_DX * NAVI_KF_DX];
	double Gk[NAVI_KF_DX * NAVI_KF_DX];
	double Rk[NAVI_KF_DZ * NAVI_KF_DZ];
	double Hk[NAVI_KF_DZ * NAVI_KF_DX];
	double Kk[NAVI_KF_DX * NAVI_KF_DZ];
	double Zk[NAVI_KF_DZ];
	double Pluse_time;
	double Data_time;
	double GPS_Last[6];
	double GPS_Now[6];
	double GPS_Delt[6];
	double Pulse_SINS_Last[6];
	double Pulse_SINS_Now[6];
	double Pulse_SINS_Delt[6];
	double Delt_Cover[6];
	double Delt_last[6];
	double Delt_now[6];
	double Delt_delt[6];
};

/**
* @简介：精对准卡尔曼滤波相关数据结构体
* @说明：
*/
struct _KALMANFILTER_ALIG
{
	bool_t Mea_flg;
	bool_t matrix_inv_flg;
	bool_t anlgn_init_flg;
	bool_t Pxx_State[ALIG_DX];
	unsigned char Pxx_over_max_cnt;
	unsigned int sins_cnt;
	double ntstu;
	double Xk[ALIG_DX];
	double Pxx[ALIG_DX * ALIG_DX];
	double Pxx_min[ALIG_DX];
	double Pxx_max[ALIG_DX];
	double Ft[ALIG_DX * ALIG_DX];
	double Qk[ALIG_DX * ALIG_DX];
	double Gk[ALIG_DX * ALIG_DX];
	double Rk[ALIG_DZ * ALIG_DZ];
	double Hk[ALIG_DZ * ALIG_DX];
	double Kk[ALIG_DX * ALIG_DZ];
	double Zk[ALIG_DZ];
};

/**
* @简介：不水平度卡尔曼滤波相关数据结构体
* @说明：
*/
struct _KALMANFILTER_LVL
{
	bool_t Mea_flg;
	bool_t matrix_inv_flg;
	bool_t anlgn_init_flg;
	bool_t eb_z_ready_flg;
	bool_t kf_fix_flg;
	bool_t Pxx_State[LVL_DX];
	unsigned char Pxx_over_max_cnt;
	unsigned int sins_cnt;
	unsigned int mean_cnt;
	double ntstu;
	double Xk[LVL_DX];
	double Pxx[LVL_DX * LVL_DX];
	double Pxx_min[LVL_DX];
	double Pxx_max[LVL_DX];
	double Ft[LVL_DX * LVL_DX];
	double Qk[LVL_DX * LVL_DX];
	double Gk[LVL_DX * LVL_DX];
	double Rk[LVL_DZ * LVL_DZ];
	double Hk[LVL_DZ * LVL_DX];
	double Kk[LVL_DX * LVL_DZ];
	double Zk[LVL_DZ];
};

/**
* @简介：传递对准卡尔曼滤波相关数据结构体
* @说明：
*/
struct _KALMANFILTER_TRANSFER_ALIG
{
	bool_t matrix_inv_flg;
	bool_t start_flg;
	bool_t active_flg;
	unsigned char Pxx_over_max_cnt;
	unsigned int master_data_cnt;
	unsigned int mucnt;
	unsigned int DurNum_TA;
	double ntstu;
	double ntsmu;
	double measurement_cycle_cnt;
	double level_arm_master[3];
	double Vel_b_lever_arm_master[3];
	double Vel_n_lever_arm_master[3];
	double wnin_master[3];
	double Att_master[3];
	double Cbn_master[9];
	double Cnb_master[9];
	double Qnb_master[4];
	double rv_slave[3];      //子惯导导航系到弹体系等效旋转矢量
	double Xk[TA_DX];
	double Pxx[TA_DX * TA_DX];
	double Pxx_Diag_Ini[TA_DX];
	double Pxx_min[TA_DX];
	double Pxx_max[TA_DX];
	double Ft[TA_DX * TA_DX];
	double Qk[TA_DX * TA_DX];
	double Gk[TA_DX * TA_DX];
	double Rk[TA_DZ * TA_DZ];
	double Hk[TA_DZ * TA_DX];
	double Kk[TA_DX * TA_DZ];
	double Zk[TA_DZ];

	double att_err_slave[3]; //子惯导的总姿态误差
	double mub_err_slave[3]; //子惯导相对主惯导的安装误差
	double vel_err_slave[3]; //子惯导的总速度误差
	double inseb[3];         //传递对准阶段估计出的子惯导的陀螺零偏
	double insdb[3];		 //传递对准阶段估计出的子惯导的加表零偏
};

/**
* @简介：惯组数据输入接口定义
* @说明：
*/
struct _IMU_DATA
{
	/*首次给惯组数据的时候置1，不用复位*/
	bool_t Data_flg;

	/*角速度，rad/s*/
	double OmgXYZ[3];

	/*加速度, m/s2*/
	double AccXYZ[3];
};

/**
* @简介：卫星导航数据输入接口定义
* @说明：
*/
struct _GNSS_DATA
{
	/**
	* @简介：脉冲到来时由综控主动置1，其余不用管（复位由组合导航进行，没到来时综控不用管）
	* 该标志位周期即为卫星导航数据的更新周期，会比卫星导航数据早一些（几十毫秒左右）到来
	* @功能：需要记录脉冲时刻的惯性导航的速度及位置，在卫星导航数据到来后计算量测值
	*/
	bool_t Pulse_flg;
	/**
	* @简介：数据到来时由综控主动置1，其余不用管（复位由组合导航进行，没到来时综控不用管）
	* 该标志位仅仅反映卫星导航数据的周期性，并不代表数据是否有效
	* @功能：需要记录脉冲时刻的惯性导航的速度及位置，在卫星导航数据到来后计算量测值
	*/
	bool_t Data_flg;
	/**
	* @简介：本包卫导数据显示定位成功时由综控主动置1，其余不用管（同脉冲标志）
	* @功能：
	*/
	bool_t LCT_flg;

	/**
	* 如果是卫星导航接收机给出的是ECEF坐标系下的速度位置
	* Gps_Pos[0]-X向坐标-m, Gps_Pos[1]-Y向坐标-m, Gps_Pos[2]-Z向坐标-m, Gps_Vel[0]-X向速度-m/s, Gps_Vel[1]-Y向速度-m/s, Gps_Vel[2]-Z向速度-m/s
	* 如果是卫星导航接收机给出的是地理坐标系下的速度位置
	* Gps_Pos[0]-纬度-rad, Gps_Pos[1]-经度-rad, Gps_Pos[2]-高度-m, Gps_Vel[0]-东向速度-m/s, Gps_Vel[1]-北向速度-m/s, Gps_Vel[2]-天向速度-m/s
	*/
	double Gps_Pos[3];
	double Gps_Vel[3];

	/*水平精度因子，用于有效性判断*/
	double H_dop;

	/*垂直精度因子，用于有效性判断*/
	double V_dop;

	/*位置精度因子，用于有效性判断*/
	double P_dop;

	/*可用星数，用于有效性判断*/
	unsigned char SatsNum;
};

struct _MASTER_DATA
{
	/*主惯导数据更新标志位*/
	bool_t data_update_flg;
	double omgxyz_master[3];
	double accxyz_master[3];
	double att_enu2rfu_312[3];
	double Venu[3];
	double lat;
	double lon;
	double alt;
};

/**
* @简介：导航坐标系位置、速度、及相关转换矩阵定义
* @说明：
*/
struct _N_SYS
{
	double Vel[3];
	double Pos[3];
	double Cnb[9];
	double Cbn[9];
};

/**
* @简介：发射坐标系位置、速度、及相关转换矩阵定义
* @说明：
*/
struct _G_SYS
{
	double Vel[3];
	double Pos[3];
	double Cng[9];
	double Cgn[9];
	double Cgb[9];
	double Cgb_fix[9];
	double Cbg[9];
};

/**
* @简介：地心坐标系位置、速度、及相关转换矩阵定义
* @说明：
*/
struct _E_SYS
{
	bool_t Cege_flg;
	double Vel[3];
	double Pos[3];
	double Cbe[9];
	double Cbe_fix[9];
	double Ceb[9];
	double Ceb_fix[9];
	double Cen[9];
	double Cne[9];
	double Ceg[9];
	double Cge[9];
};

/**
* @简介：发射惯性系坐标系位置、速度、及相关转换矩阵定义
* @说明：
*/
struct _A_SYS
{
	double Vel[3];
	double Pos[3];
	double Cab[9];
	double Cab_fix[9];
	double Cba[9];
	double Cba_fix[9];
	double Cag[9];
	double Cga[9];
	double Cna[9];
	double Can[9];
};

/**
* @简介：其他姿态定义
* @说明：
*/
struct _ATT_MISSILE
{
	double C_NUEtoFUR[9];
	double C_GtoFUR[9];
	double C_AtoFUR[9];
	double C_AtoFUR_fix[9];
	double ENUtoRFU_312[3];
	double NUEtoFUR_231[3];
	double GtoFUR_321[3];
	double AtoFUR_321[3];
	double AtoFUR_321_fix[3];
};

/**
* @简介：位置速度相关的地球参数定义
* @说明：
*/
struct _EARTH
{
	/*惯性导航相关地球参数*/
	double sl;
	double cl;
	double tl;
	double sl2;
	double sl4;
	double RN;
	double RNh;
	double clRNh;
	double RMh;
	double wnie[3];
	double wnen[3];
	double wnin[3];
	double wnien[3];
	double g;
	double gcc[3];
	/*发射系地球参数*/
	double ethLat;
	double ecdis;
	double ecdis_XYZ[3];
	double Cnvctd_Vel[3];
	double Gravity_n[3];
};

/**
* @简介：导航提供给飞控的参数定义
* @说明：
*/
struct _NAVITOFLYCTRL
{
	double Sc;							// 射程
	double xingcheng;					// 行程
	double Vel_G;               		// 发射系合成速度
	double Vel_U;						// 天速
	double Pos_G_XYZ[3];                // 发射系位置
	double Vel_G_XYZ[3];                // 发射系速度
	double BLH[3];						// 导弹当前纬经高(rad)
	double N_B_XYZ[3];                  // 弹体系过载
	double Vel_B_XYZ[3];				// 弹体系速度
	double Omg_A_XYZ[3];                // 相对惯性空间的弹体角速度
	double Angle_G_PYR[3];				// 弹体系相对于发射系俯仰角pitch(0)、偏航角yaw(1)、滚转角roll(2)
	double Angle_A_PYR[3];              // 弹体系相对于发惯系俯仰角pitch(0)、偏航角yaw(1)、滚转角roll(2)
	double Angle_A_PYR_fix[3];          // 弹体系相对于发惯系俯仰角pitch(0)、偏航角yaw(1)、滚转角roll(2)
	double Gravity_A[3];				// 发惯系重力加速度三分量
	double EarthRxyz_Init[4];			// 发射点地心矢径三分量及合矢径，Rx(0),Ry(1),Rz(2),R(3)
	double WdSight_B;					// 弹体系轴向视速度
	double Veltd_A[3];					// 减去牵连速度的发惯系速度
	double EtoG[3][3];					// 地心系到发射系转换矩阵
	double GtoA[3][3];					// 发射系到发惯系转换矩阵
	double AtoB[3][3];					// 发惯系到弹体系转换矩阵
	double Acc_G[3];					// 发射系加速度
	double time_A_sys;					// 发射惯性系建立时间
};


/**
* @简介：组合导航初始化参数封装结构体
*/
struct _INITPARAMS
{
	unsigned int Freq_IMU;
	unsigned int Freq_timeupdate;
	unsigned int Freq_meaupdate;
	unsigned int Freq_master_update;
	unsigned int Duration_CA;
	unsigned int Duration_FA;
	unsigned int Duration_TA;
	double level_arm_reciver[3]; /*卫星导航接收机杆臂矢量(m)，卫星导航接收机天线相对惯组的矢量在弹体系中的分量*/
	double level_arm_master[3];  /*主惯导杆臂矢量(m)，卫星导航接收机天线相对惯组的矢量在弹体系中的分量*/

	ALIGN_MODE AlignMode;
	IMU_DATA_MODE Imu_Data_Mode;
	FIX_MODE Fix_mode;
	GPS_DATA_MODE Gps_Data_Mode;
	PULSE_DATA_TRIGGER_MODE Pulse_Data_Trigger_Mode;
};

/**
* @简介：导航计算过程中相关参数定义
* @说明：该结构体需要综控声明
*/
struct _INTERNAL
{
	/*惯性导航数据中间变量结构体*/
	SINS_DATA SINSdata;
	/*地球模型相关参数结构体*/
	EARTH eth;
	/*组合导航kalman滤波数据结构体*/
	KALMANFILTER_NAVI NaviKfMat;
	/*自对准kalman滤波数据结构体*/
	KALMANFILTER_ALIG AligKfMat;
	/*不水平度kalman滤波数据结构体*/
	KALMANFILTER_LVL LvlKfMat;
	/*传递对准kalman滤波数据结构体*/
	KALMANFILTER_TRANSFER_ALIG trans_align;

	/*自对准函数指针*/
	NAVI_PHASE_RESPONSE(*align_function)(INTERNAL*, NAVI_INPUT*);
	/*惯组数据转换函数指针*/
	void(*imu_trans_function)(double*, double*);
	/*组合导航修正函数指针*/
	void(*integral_navigation_fix_function)(INTERNAL*);
	/*kalman修正量限幅函数指针*/
	bool_t(*Xk_judgement_function)(double*);
	/*卫星导航数据接收函数指针*/
	void(*gps_data_process_function)(double*, double*, double*);
	/*脉冲及数据触发函数指针*/
	void(*pulse_data_trigger_function)(INTERNAL*, NAVI_INPUT*);
};

/**
* @简介：导航输入参数定义
* @说明：该结构体需要综控声明
*/
struct _NAVI_INPUT
{
	/*发射系建立允许标志*/
	bool_t G_sys_permission;

	/*视速度计算允许标志*/
	bool_t WdSight_B_flg;
	
	/*惯性导航复位*/
	bool_t SINS_reset;

	/*飞行阶段标识*/
	unsigned char Fly_fhase_flg;

	/*the initial value of attitude(rad), velocity(m/s) and position(rad, rad, m) in east-north-up system*/
	/*初始姿态位置速度
	0-俯仰角（rad），1-滚转角（rad），2-偏航角（rad）
	3-东向速度（m/s），4-北向速度（m/s），5-天向速度（m/s）
	6-纬度（rad），7-经度（rad），8-高度（m）*/
	double Avp0[9];
	
	/*B: lat(rad), L: lon(rad), H: alt(m), A: deriction(rad)*/
	/*发射点信息
	0-纬度(rad)，1-经度(rad)，2-高度(m), 3-射向(rad)*/
	double Origin_Gsys_BLHA[4];

	/*IMU data
	惯组数据*/
	IMU_DATA Imu;

	/*GPS data
	卫星导航数据*/
	GNSS_DATA Gnss;

	/*导航阶段控制标志位输入接口*/
	NAVI_PHASE_COMMAND phase_command;

	/*传递对准主惯导信息*/
	MASTER_DATA master;
};

/**
* @简介：导航输出参数定义
* @说明：该结构体需要综控声明
*/
struct _NAVI_OUTPUT
{
	unsigned int Counter_sins;
	unsigned int Counter_kal;
	NAVI_ERROR_CODE Error_Code;
	NAVI_PHASE_RESPONSE PhaseFlg; /*阶段标志位*/
	N_SYS Avp_n; /*att(rad), vel(m/s) and pos(rad, rad, m) in in east-north-up system*/
	G_SYS Avp_g; /*att(rad), vel(m/s) and pos(m) in in launch system*/
	A_SYS Avp_a; /*att(rad), vel(m/s) and pos(m) in in inertial-launch system*/
	E_SYS Avp_e;
	ATT_MISSILE Att;
	NAVITOFLYCTRL NavitoFlyCtrl;
};

/**
* @主要接口函数介绍-1：initial_navigation--导航初始化函数
* Freq_IMU--惯组数据更新频率（Hz），Freq_timeupdate--组合导航卡尔曼滤波时间更新部分频率（Hz），Freq_meaupdate--组合导航卡尔曼滤波量测部分更新频率（Hz）
* Duration_CA--粗对准时间（sec），Duration_FA--精对准时间（sec），AlignMode--对准模式，Imu_Data_Mode--惯组数据模式，Fix_mode--组合导航修正模式
* Gps_Data_Mode--卫星导航数据模式，s_IntStrct_ini--算法中间变量结构体指针
*/
unsigned char initial_navigation(INITPARAMS* init_paras, INTERNAL* s_IntStrct_ini);

/**
* @主要接口函数介绍-2：sins_navigation--导航算法函数入口
* s_Nain--数据输入结构体，s_Naout--数据输出结构体， s_IntStrct--算法中间变量结构体指针
*/
NAVI_PHASE_RESPONSE main_navigation(NAVI_INPUT* s_Nain, NAVI_OUTPUT* s_Naout, INTERNAL* s_IntStrct);


/**
* @主要接口函数介绍-3：integral_navigation_measurement_update--组合导航卡尔曼滤波量测更新算法
*（本函数默认在sins_navigation中调用,若需要拆分卡尔曼滤波的时间更新和量测更新，本函数需要单独调用）
* s_Nain--数据输入结构体，s_Naout--数据输出结构体， s_IntStrct--算法中间变量结构体指针
*/
void integral_navigation_measurement_update(NAVI_INPUT* s_Nain_int_navi, INTERNAL* s_IntStrct_int_navi);

/**
* @剩余封装函数
*/
void DoubleVectortoQnb(double vn1[3], double vn2[3], double vb1[3], double vb2[3], double qnb[4]);
void Diffusion_Cnb(double Cnb[9], double Cbn[9], double Qnb[4], double Att[3]);
void Diffusion_Cbn(double Cbn[9], double Cnb[9], double Qnb[4], double Att[3]);
void Diffusion_Qnb(double Qnb[4], double Cnb[9], double Cbn[9], double Att[3]);
void Diffusion_Att(double Att[3], double Cnb[9], double Cbn[9], double Qnb[4]);
void Trans_Cbn2Att(double Cbn[9], double Att[3], unsigned int squency);
void Trans_Cnb2Qnb(double Cnb[9], double Qnb[4]);
void cnscl(double* Omg, double* Acc, double* phim, double* dvbm);
void qupdt(double q1[4], double rv[3]);
void qupdt2(double qnb0[4], double rv_ib[3], double rv_in[3]);
void i0fvp(double t, double lat, double  pi0[3]);
void rv2m(double rv[3], double m[9]);
void rotv(double rv[3], double vi[3], double vo[3]);
void rv2q(double rv[3], double q[4]);
void qmul(double q[4], double q1[4], double q2[4]);
void qmulv(double Qnb[4], double Vector_b[3], double Vector_n[3]);
void qdelphi(double q[4], double tmp[3]);
void q2rv(double* rv, double* q);
void Matrix_Mul(unsigned int Lm, unsigned int Ln, unsigned int Rn, double* L_Matrix, double* R_Matrix, double* Out_Matrix);
void Matrix_Mul_333(double* L_Matrix, double* R_Matrix, double* Out_Matrix);
void Matrix_Mul_331(double* L_Matrix, double* R_Matrix, double* Out_Matrix);
void Matrix_MulConst(unsigned int m, unsigned int n, double* In_Matrix, double Constant, double* Out_Matrix);
void Matrix_ABAT(unsigned int Am, unsigned int An, double* Matrix_A, double* Matrix_B, double* Out_Matrix);
int Matrix_Inverse(double* const pdIoMat, const int iDim);
void Matrix_Trans(unsigned int m, unsigned int n, double* In_Matrix, double* Out_Matrix);
unsigned char Matrix_Inv(double* Matrix, unsigned char n);
void Matrix_Sub(unsigned int m, unsigned int n, double* Matrix1, double* Matrix2, double* Out_Matrix);
void Matrix_Add(unsigned int m, unsigned int n, double* Matrix1, double* Matrix2, double* Out_Matrix);
void cros(double a[3], double b[3], double c[3]);
double norm3(double data[3]);
double norm4(double data[4]);
void Matrix_SkewSy(double constant, double* Vec, double* skew_symmetric_matrix);
void Matrix_Copy(unsigned char m_orig, unsigned char n_orig, unsigned char m, unsigned char n, unsigned char k, double* Mat_dest, double* Mat_sour);
void integral_navigation_time_update(NAVI_INPUT* s_Nain_int_navi, INTERNAL* s_IntStrct_int_navi);
bool_t imu_data_process(double* OmgXYZ, double* AccXYZ, INTERNAL* IntStrct_imudata);
void RFU(double* OmgXYZ, double* AccXYZ);
void FUR(double* OmgXYZ, double* AccXYZ);
void FRD(double* OmgXYZ, double* AccXYZ);
void UBR(double* OmgXYZ, double* AccXYZ);
void DFR(double* OmgXYZ, double* AccXYZ);
NAVI_PHASE_RESPONSE align_all_att_externel(INTERNAL* s_IntStrct_align, NAVI_INPUT* s_Nain_align);
NAVI_PHASE_RESPONSE align_psi_externel(INTERNAL* s_IntStrct_align, NAVI_INPUT* s_Nain_align);
NAVI_PHASE_RESPONSE align_only_croase(INTERNAL* s_IntStrct_align, NAVI_INPUT* s_Nain_align);
NAVI_PHASE_RESPONSE align_croase_fine(INTERNAL* s_IntStrct_align, NAVI_INPUT* s_Nain_align);
NAVI_PHASE_RESPONSE align_all_att_externel_fine(INTERNAL* s_IntStrct_align, NAVI_INPUT* s_Nain_align);
NAVI_PHASE_RESPONSE align_transfer(INTERNAL* s_IntStrct_align, NAVI_INPUT* s_Nain_align);
void gps_data_process_ENU(double* pos_blh, double* vel_enu, double* gps_now);
void gps_data_process_ECEF(double* pos_ecef, double* vel_ecef, double* gps_now);
void gps_data_process_PXYZ_VENU(double* pos_ecef, double* vel_enu, double* gps_now);
void gps_data_process_BLH_VXYZ(double* pos_blh, double* vel_ecef, double* gps_now);
void trigger_internel(INTERNAL* s_IntStrct_trigger, NAVI_INPUT* s_Nain_trigger);
void trigger_externel(INTERNAL* s_IntStrct_trigger, NAVI_INPUT* s_Nain_trigger);
void integral_navigation_fix_VP(INTERNAL* s_IntStrct_fix);
void integral_navigation_fix_AVP(INTERNAL* s_IntStrct_fix);
void integral_navigation_fix_AVPED(INTERNAL* s_IntStrct_fix);
void integral_navigation_fix_Adaptive(INTERNAL* s_IntStrct_fix);
bool_t Leverness(INTERNAL* internal_level, NAVI_INPUT* s_Nain_CA);
bool_t Coarse_Align(INTERNAL* s_IntStrct_CA, NAVI_INPUT* s_Nain_CA);
bool_t Fine_Align(KALMANFILTER_ALIG* AligKfMat, INTERNAL* IntStrct_align);
bool_t levelness_Align(KALMANFILTER_LVL* LvlKfMat, INTERNAL* IntStrct_align);
void Earth(EARTH* eth, double* Venu, double Lat, double Alt);
void sins_update(INTERNAL* s_IntStrct_SINS, double* Avp0);
void self_align_kf_Init(KALMANFILTER_ALIG* AligKfMat);
void levelness_kf_Init(KALMANFILTER_LVL* LvlKfMat);
void trans_align_kf_Init(KALMANFILTER_TRANSFER_ALIG* TA_kfMat);
void trans_align_kf_matrix(KALMANFILTER_TRANSFER_ALIG* TA_kfMat_matrix, SINS_DATA* SINSdata_matrix, MASTER_DATA* Master_Data);
void trans_align_Hk(KALMANFILTER_TRANSFER_ALIG* TA_kfMat_Hk, SINS_DATA* SINSdata_TA_Hk, MASTER_DATA* Master_Data_Hk);
void trans_align_kf_time_update(KALMANFILTER_TRANSFER_ALIG* TA_kfMat_matrix, INTERNAL* s_IntStrct_matrix);
void trans_align_kf_measurement_update(KALMANFILTER_TRANSFER_ALIG* TA_kfMat_matrix, INTERNAL* s_IntStrct_matrix);
void navi_kf_Init(KALMANFILTER_NAVI* NaviKfMat);
void navi_kf_Pxx_Init_dynamic(KALMANFILTER_NAVI* NaviKfMat);
void NaviKf_Matrix(KALMANFILTER_NAVI* Kf, SINS_DATA* Sins, EARTH* Eth);
void Kf_timeupdate(double* Ft, double* X, double* Pxx, double* Gk, double* Qk, unsigned char Dx, unsigned char Dz);
bool_t Kf_measupdate(double* X, double* Pxx, double* Rk, double* H, double* Kk, double* Zk, unsigned char Dx, unsigned char Dz);
void navigation_output(INTERNAL* s_IntStrct_Out, NAVI_INPUT* s_Nain_In, NAVI_OUTPUT* s_Naout_Out);
bool_t JudgeLIM_ImuData(double* ImuOmg, double* ImuAcc);
bool_t JudgeEff_FULL(double* GPS, double* SINS);
bool_t JudgeEff_DELTA(double* GPS_Delta, double* SINS_Delta);
bool_t JudgeLIM_Xk_VP(double* Xk);
bool_t JudgeLIM_Xk_AVP(double* Xk);
bool_t JudgeLIM_Xk_AVPED(double* Xk);
bool_t JudgeLIM_Xk_Phi(double* Xk_phi);
bool_t JudgeLIM_Xk_Vel(double* Xk_vel);
bool_t JudgeLIM_Xk_Pos(double* Xk_pos);
bool_t JudgeLIM_Xk_EB(double* Xk_pos);
bool_t JudgeLIM_Xk_DB(double* Xk_pos);
bool_t JudgeLIM_Pxx(double* Pxx_diag, double* Limitition);
void Constraint(double* var, double var_max);
void Pxx_Constrain(unsigned char i, double* Pxx, bool_t* state, double* pmin, double* pmax, unsigned char dx);
void Diffusion_avp(N_SYS* avp_Nsys, G_SYS* avp_Gsys, A_SYS* avp_Asys, E_SYS* avp_Esys, EARTH* Eth, ATT_MISSILE* Attsys, SINS_DATA* Data_SINS, double Lat0, double Lon0, double Alt0, double Azi0, double ASys_Time);
void EthDist_LaunchZero(double* ethLat, double* ecdis, double* ecdis_XYZ, double Lat0, double Azi0);
void ConvextedVel(double* Cnvctd_Vel, double* ecdis_XYZ, double* Pos_a, double Lat0, double Azi0);
void ENUToE_avp(double* Pos_n, double* Vel_n, double* Pos_e, double* Vel_e, double* Cen, double* Cne);
void EToENU_avp(double* Pos_e, double* Vel_e, double* Pos_n, double* Vel_n);
void Cal_Cege(double dAzi, double dLat, double dLon, double* Ceg, double* Cge);
void GToA_avp(double* Pos_g, double* Vel_g, double* Pos_a, double* Vel_a, double* ecdis_XYZ, double* Cnvctd_Vel, double Lat0, double Azi0, double ASys_Time, double* Cag, double* Cga);
void AToG_avp(double* Pos_a, double* Vel_a, double* Pos_g, double* Vel_g, double* ecdis_XYZ, double* Cnvctd_Vel, double Lat0, double Azi0, double ASys_Time, double* Cga, double* Cag);
void EtoG_avp(double* Pos_e, double* Vel_e, double* Pos_g, double* Vel_g, double* ecdis_XYZ, double* Cge);
void GtoE_avp(double* Pos_g, double* Vel_g, double* Pos_e, double* Vel_e, double* ecdis_XYZ, double* Ceg);
double Cal_Range(double* Pos_g, double* ecdis_XYZ);
#endif

