#include <math.h>
#include <string.h>
#include "navi_algorithm.h"
#include "SafeFunction.h"

#ifdef Test
extern double AlignKf_Xk[ALIG_DX], AlignKf_PxxDiag[ALIG_DX],
NaviKf_Xk[NAVI_KF_DX], NaviKf_PxxDiag[NAVI_KF_DX],
Delta_last[6], Delta_now[6], Delta_delta[6],
LevelKf_Xk[LVL_DX], LevelKf_PxxDiag[LVL_DX],
TA_Xk[TA_DX], TA_PxxDiag[TA_DX];
extern unsigned char flg_fhase, tmp_i;
#endif // TEST

double KFt_X_tmp[NAVI_KF_DX] = { 0.0 };
double KFt_M_temp1[NAVI_KF_DX * NAVI_KF_DX] = { 0.0 };
double KFt_M_temp2[NAVI_KF_DX * NAVI_KF_DX] = { 0.0 };
double KFm_M_temp1[NAVI_KF_DX * NAVI_KF_DX] = { 0.0 };
double KFm_M_temp2[NAVI_KF_DX * NAVI_KF_DX] = { 0.0 };
double KFm_M_temp3[NAVI_KF_DX * NAVI_KF_DX] = { 0.0 };
double KFm_M_temp4[NAVI_KF_DX * NAVI_KF_DX] = { 0.0 };

unsigned char initial_navigation(INITPARAMS* init_paras, INTERNAL* s_IntStrct_ini)
{
	if (NULL == init_paras || NULL == s_IntStrct_ini) {
		return 0;
	}
	memset(s_IntStrct_ini, 0, sizeof(INTERNAL));

	/*输入参数完整性检查*/
	if (init_paras->Freq_IMU <= 0 || init_paras->Freq_timeupdate <= 0 || init_paras->Freq_meaupdate <= 0) {
		/*初始化参数无效*/
		s_IntStrct_ini->NaviKfMat.Error_Code = INI_FAILURE;
		return 0;
	}

	/*初始参数计算*/
	s_IntStrct_ini->SINSdata.DurNum_CA = init_paras->Duration_CA * init_paras->Freq_IMU;
	s_IntStrct_ini->SINSdata.DurNum_FA = init_paras->Duration_FA * init_paras->Freq_IMU;
	s_IntStrct_ini->SINSdata.Freq_IMU = init_paras->Freq_IMU;
	s_IntStrct_ini->SINSdata.nts = 1.0 / (double)init_paras->Freq_IMU;
	s_IntStrct_ini->NaviKfMat.tucnt = (unsigned int)(init_paras->Freq_IMU / init_paras->Freq_timeupdate);
	s_IntStrct_ini->NaviKfMat.mucnt = (unsigned int)(init_paras->Freq_IMU / init_paras->Freq_meaupdate);
	s_IntStrct_ini->NaviKfMat.ntstu = s_IntStrct_ini->NaviKfMat.tucnt * s_IntStrct_ini->SINSdata.nts;
	s_IntStrct_ini->NaviKfMat.ntsmu = 1.0 / (double)init_paras->Freq_meaupdate;
	s_IntStrct_ini->SINSdata.Qnb[0] = 1.0;
	s_IntStrct_ini->SINSdata.Qnb_no_fix[0] = 1.0;
	s_IntStrct_ini->SINSdata.SINS_First_flg = 1;
	s_IntStrct_ini->AligKfMat.ntstu = s_IntStrct_ini->SINSdata.nts;
	s_IntStrct_ini->LvlKfMat.ntstu = s_IntStrct_ini->SINSdata.nts;
	memcpy(s_IntStrct_ini->NaviKfMat.level_arm_reciver, init_paras->level_arm_reciver, 3 * sizeof(double));
	s_IntStrct_ini->SINSdata.qibb_CA[0] = 1.0;

	/*选择初始对准模式*/
	switch (init_paras->AlignMode)
	{
	case ALLEXT_ONE:
		s_IntStrct_ini->align_function = align_all_att_externel;
		break;
	case PSIEXT_TWO:
		s_IntStrct_ini->align_function = align_psi_externel;
		break;
	case CROASE_THR:
		s_IntStrct_ini->align_function = align_only_croase;
		break;
	case CRSFIN_FOU:
		s_IntStrct_ini->align_function = align_croase_fine;
		break;
	case FINE_FIV:
		s_IntStrct_ini->align_function = align_all_att_externel_fine;
		break;
	case TRANSFER_SIX:
		s_IntStrct_ini->trans_align.ntstu = 1.0 / (double)init_paras->Freq_master_update;
		s_IntStrct_ini->trans_align.ntsmu = s_IntStrct_ini->trans_align.ntstu;
		s_IntStrct_ini->trans_align.mucnt = (unsigned int)(init_paras->Freq_IMU / init_paras->Freq_master_update);
		memcpy(s_IntStrct_ini->trans_align.level_arm_master, init_paras->level_arm_master, 3 * sizeof(double));
		s_IntStrct_ini->trans_align.DurNum_TA = init_paras->Duration_TA * init_paras->Freq_IMU;
		s_IntStrct_ini->align_function = align_transfer;
		break;
	default:
		s_IntStrct_ini->NaviKfMat.Error_Code = INI_FAILURE;
		return 0;
	}
	/*选择惯组数据模式*/
	switch (init_paras->Imu_Data_Mode)
	{
	case FUR_ONR:
		s_IntStrct_ini->imu_trans_function = FUR;
		break;
	case RFU_TWO:
		s_IntStrct_ini->imu_trans_function = RFU;
		break;
	case FRD_THR:
		s_IntStrct_ini->imu_trans_function = FRD;
		break;
	case UBR_FOU:
		s_IntStrct_ini->imu_trans_function = UBR;
		break;
	case DFR_FIV:
		s_IntStrct_ini->imu_trans_function = DFR;
		break;
	default:
		s_IntStrct_ini->NaviKfMat.Error_Code = INI_FAILURE;
		return 0;
	}
	/*选择组合导航修正模式*/
	switch (init_paras->Fix_mode)
	{
	case VP_ONE:
		s_IntStrct_ini->integral_navigation_fix_function = integral_navigation_fix_VP;
		s_IntStrct_ini->Xk_judgement_function = JudgeLIM_Xk_VP;
		break;
	case AVP_TWO:
		s_IntStrct_ini->integral_navigation_fix_function = integral_navigation_fix_AVP;
		s_IntStrct_ini->Xk_judgement_function = JudgeLIM_Xk_AVP;
		break;
	case AVPED_THR:
		s_IntStrct_ini->integral_navigation_fix_function = integral_navigation_fix_AVPED;
		s_IntStrct_ini->Xk_judgement_function = JudgeLIM_Xk_AVPED;
		break;
	case AVP_Adaptive_FOU:
		s_IntStrct_ini->integral_navigation_fix_function = integral_navigation_fix_Adaptive;
		s_IntStrct_ini->Xk_judgement_function = JudgeLIM_Xk_AVPED;
		break;
	default:
		s_IntStrct_ini->NaviKfMat.Error_Code = INI_FAILURE;
		return 0;
	}
	/*选择卫星导航接收机数据模式*/
	switch (init_paras->Gps_Data_Mode)
	{
	case ENU_ONE:
		s_IntStrct_ini->gps_data_process_function = gps_data_process_ENU;
		break;
	case ECEF_TWO:
		s_IntStrct_ini->gps_data_process_function = gps_data_process_ECEF;
		break;
	case PXYZ_VENU:
		s_IntStrct_ini->gps_data_process_function = gps_data_process_PXYZ_VENU;
		break;
	case BLH_VXYZ:
		s_IntStrct_ini->gps_data_process_function = gps_data_process_BLH_VXYZ;
		break;
	default:
		s_IntStrct_ini->NaviKfMat.Error_Code = INI_FAILURE;
		return 0;
	}
	/*选择卫星导航接收机脉冲及数据标志位触发模式*/
	switch (init_paras->Pulse_Data_Trigger_Mode)
	{
	case EXTERNEL_ONE:
		s_IntStrct_ini->pulse_data_trigger_function = trigger_externel;
		break;
	case INTERNEL_TWO:
		s_IntStrct_ini->pulse_data_trigger_function = trigger_internel;
		break;
	default:
		s_IntStrct_ini->NaviKfMat.Error_Code = INI_FAILURE;
		return 0;
	}
	s_IntStrct_ini->SINSdata.IsInitial = 1;
	s_IntStrct_ini->NaviKfMat.Error_Code = INIT_FINISHED;/*导航初始化完成*/
	return 1;
}

NAVI_PHASE_RESPONSE main_navigation(NAVI_INPUT* s_Nain, NAVI_OUTPUT* s_Naout, INTERNAL* s_IntStrct)
{
	NAVI_PHASE_RESPONSE State_tmp = STAERROR;
	if (!s_Nain || !s_Naout || !s_IntStrct || !s_IntStrct->SINSdata.IsInitial || !s_Nain->Imu.Data_flg) {
		return STAERROR;
	}

	if (s_Nain->phase_command != STANDBY_ZER)
	{
		s_IntStrct->SINSdata.Num++;
	}

	if (0xFFFFFFFF == s_IntStrct->SINSdata.Num)
	{
		/*reset*/
		s_IntStrct->SINSdata.Num = 2;
	}

	/*惯组数据阈值判断, 坐标系转换及补偿*/
	if (!imu_data_process(s_Nain->Imu.OmgXYZ, s_Nain->Imu.AccXYZ, s_IntStrct))
	{
		return STAERROR;
	}

	State_tmp = STAERROR;

	/*导航阶段切换*/
	switch (s_Nain->phase_command)
	{
	case ALIGNMENT_ONE: /*对准阶段：*/
		s_IntStrct->NaviKfMat.Error_Code = ALIGNMENT_PROCESSING;/*初始对准状态标识*/
		State_tmp = s_IntStrct->align_function(s_IntStrct, s_Nain);
		break;

	case PRESINS_TWO:/*射前导航阶段：*/
		s_IntStrct->NaviKfMat.Error_Code = PRE_LAUNCH_PROCESSING;/*射前导航状态标识*/
		State_tmp = PRESINS_ING;
		break;

	case SINS_THR:/*惯性导航阶段：*/
		if (s_IntStrct->SINSdata.Coarseflg || s_IntStrct->SINSdata.Fineflg)
		{
			if (s_Nain->SINS_reset)
			{
				s_Nain->SINS_reset = 0;
				s_IntStrct->SINSdata.SINS_First_flg = 1;
			}
			sins_update(s_IntStrct, s_Nain->Avp0);
			State_tmp = SINS_ING;
		}
		break;

	case INAV_FOU:/*组合导航阶段：*/
		if (s_IntStrct->SINSdata.Coarseflg || s_IntStrct->SINSdata.Fineflg)
		{
			/*动态重启，提高敏感性(功能关闭，提高卡尔曼滤波的动态敏感性可通过增加系统噪声的方式)*/
			if ((s_IntStrct->NaviKfMat.Kalman_continuous_Cnt > (unsigned int)(NAVI_RESET_TIME / s_IntStrct->NaviKfMat.ntsmu))
				&& (0 == s_IntStrct->NaviKfMat.Kalman_continuous_Cnt % (unsigned int)(NAVI_RESET_TIME / s_IntStrct->NaviKfMat.ntsmu))
				&& (0 == s_IntStrct->NaviKfMat.reset_dynamic))
			{
				s_IntStrct->NaviKfMat.reset_dynamic = 0;/*功能关闭*/
			}

			/*卫星导航接收机脉冲及数据标志位周期时长检测*/
			s_IntStrct->pulse_data_trigger_function(s_IntStrct, s_Nain);

			/*组合导航修正*/
			s_IntStrct->integral_navigation_fix_function(s_IntStrct);

			/*惯性导航*/
			if (s_Nain->SINS_reset)
			{
				s_Nain->SINS_reset = 0;
				s_IntStrct->SINSdata.SINS_First_flg = 1;
			}
			sins_update(s_IntStrct, s_Nain->Avp0);

			/*动力段结束后进行kalman滤波重启
			if((s_Nain->Fly_fhase_flg > 1)&&(!s_IntStrct->NaviKfMat.resrt_outside_done))
			{
				s_IntStrct->NaviKfMat.resrt_outside_done = 1;
				s_IntStrct->NaviKfMat.STR_flg = 0;
			}*/

			if (s_IntStrct->SINSdata.Num_SINS % s_IntStrct->NaviKfMat.tucnt == 0)
			{
				/*组合导航时间更新*/
				integral_navigation_time_update(s_Nain, s_IntStrct);
			}

			/*组合导航量测更新()*/
			integral_navigation_measurement_update(s_Nain, s_IntStrct);
			State_tmp = INAV_ING;
		}
		break;
	default:
		break;
	}/*end of switch (s_phase_flg)*/

#ifdef lat_is_available_in_alignment
	/*如果飞行诸元在自对准之前就装订
	* 那么在设定的自对准结束时刻（ALIGNMENT_END == State_tmp）就可以进行输出了
	* 需要说明的是，ALIGNMENT_END == State_tmp之后，如果外部没有切换到惯性导航或者组合导航，那么仍然会继续进行自对准
	* */
	if (SINS_ING == State_tmp || INAV_ING == State_tmp || ALIGNMENT_END == State_tmp)
	{
		navigation_output(s_IntStrct, s_Nain, s_Naout);
	}
#else
	/*如果飞行诸元在自对准装订之后，那就等惯性导航的时候再进行输出*/
	if (SINS_ING == State_tmp || INAV_ING == State_tmp)
	{
		navigation_output(s_IntStrct, s_Nain, s_Naout);
	}
#endif // lat_is_available_in_alignment

	s_Naout->PhaseFlg = State_tmp;
	s_Naout->Error_Code = s_IntStrct->NaviKfMat.Error_Code;
	return State_tmp;
}

bool_t imu_data_process(double* OmgXYZ, double* AccXYZ, INTERNAL* IntStrct_imudata)
{
	if (0 == JudgeLIM_ImuData(OmgXYZ, AccXYZ))
	{
		if (1 == IntStrct_imudata->SINSdata.Num)
		{
			/*惯组是数据首包即异常，函数跳出，不做算法*/
			IntStrct_imudata->SINSdata.Num = 0;
			return 0;
		}
		else
		{
			/*中途异常，沿用上一拍数据*/
			memcpy(IntStrct_imudata->SINSdata.phim, IntStrct_imudata->SINSdata.phim_last, 3 * sizeof(double));
			memcpy(IntStrct_imudata->SINSdata.dvbm, IntStrct_imudata->SINSdata.dvbm_last, 3 * sizeof(double));
		}
	}
	else
	{
		/*full value to increment value*/
		Matrix_MulConst(3, 1, OmgXYZ, IntStrct_imudata->SINSdata.nts, IntStrct_imudata->SINSdata.dOmgXYZ);
		Matrix_MulConst(3, 1, AccXYZ, IntStrct_imudata->SINSdata.nts, IntStrct_imudata->SINSdata.dAccXYZ);
		/*坐标系转换*/
		IntStrct_imudata->imu_trans_function(IntStrct_imudata->SINSdata.dOmgXYZ, IntStrct_imudata->SINSdata.dAccXYZ);

		/*陀螺零漂补偿*/
		IntStrct_imudata->SINSdata.dOmgXYZ[0] -= IntStrct_imudata->SINSdata.Inseb[0] * IntStrct_imudata->SINSdata.nts;
		IntStrct_imudata->SINSdata.dOmgXYZ[1] -= IntStrct_imudata->SINSdata.Inseb[1] * IntStrct_imudata->SINSdata.nts;
		IntStrct_imudata->SINSdata.dOmgXYZ[2] -= IntStrct_imudata->SINSdata.Inseb[2] * IntStrct_imudata->SINSdata.nts;
		IntStrct_imudata->SINSdata.dAccXYZ[0] -= IntStrct_imudata->SINSdata.Insdb[0] * IntStrct_imudata->SINSdata.nts;
		IntStrct_imudata->SINSdata.dAccXYZ[1] -= IntStrct_imudata->SINSdata.Insdb[1] * IntStrct_imudata->SINSdata.nts;
		IntStrct_imudata->SINSdata.dAccXYZ[2] -= IntStrct_imudata->SINSdata.Insdb[2] * IntStrct_imudata->SINSdata.nts;

		/*Coning & sculling compensation*/
		cnscl(IntStrct_imudata->SINSdata.dOmgXYZ, IntStrct_imudata->SINSdata.dAccXYZ, IntStrct_imudata->SINSdata.phim, IntStrct_imudata->SINSdata.dvbm);
		/*store last IMUdata*/
		memcpy(IntStrct_imudata->SINSdata.phim_last, IntStrct_imudata->SINSdata.phim, 3 * sizeof(double));
		memcpy(IntStrct_imudata->SINSdata.dvbm_last, IntStrct_imudata->SINSdata.dvbm, 3 * sizeof(double));
	}
	Matrix_MulConst(3, 1, IntStrct_imudata->SINSdata.phim, (double)IntStrct_imudata->SINSdata.Freq_IMU, IntStrct_imudata->SINSdata.OmgXYZ);
	Matrix_MulConst(3, 1, IntStrct_imudata->SINSdata.dvbm, (double)IntStrct_imudata->SINSdata.Freq_IMU, IntStrct_imudata->SINSdata.AccXYZ);
	return 1;
}
void RFU(double* OmgXYZ, double* AccXYZ)
{
	//不做任何处理
}
void FUR(double* OmgXYZ, double* AccXYZ)
{
	//输入是前上右，转换成右前上
	double tmp[3] = { 0.0,0.0,0.0 };
	tmp[0] = OmgXYZ[2];
	tmp[1] = OmgXYZ[0];
	tmp[2] = OmgXYZ[1];
	OmgXYZ[0] = tmp[0];
	OmgXYZ[1] = tmp[1];
	OmgXYZ[2] = tmp[2];
	tmp[0] = AccXYZ[2];
	tmp[1] = AccXYZ[0];
	tmp[2] = AccXYZ[1];
	AccXYZ[0] = tmp[0];
	AccXYZ[1] = tmp[1];
	AccXYZ[2] = tmp[2];
}
void FRD(double* OmgXYZ, double* AccXYZ)
{
	//输入是前右下，转换成右前上
	double tmp[3] = { 0.0,0.0,0.0 };
	tmp[0] = OmgXYZ[1];
	tmp[1] = OmgXYZ[0];
	tmp[2] = OmgXYZ[2] * -1.0;
	OmgXYZ[0] = tmp[0];
	OmgXYZ[1] = tmp[1];
	OmgXYZ[2] = tmp[2];
	tmp[0] = AccXYZ[1];
	tmp[1] = AccXYZ[0];
	tmp[2] = AccXYZ[2] * -1.0;
	AccXYZ[0] = tmp[0];
	AccXYZ[1] = tmp[1];
	AccXYZ[2] = tmp[2];
}
void UBR(double* OmgXYZ, double* AccXYZ)
{
	//输入是上后右，转换成右前上
	double tmp[3] = { 0.0,0.0,0.0 };
	tmp[0] = OmgXYZ[2];
	tmp[1] = OmgXYZ[1] * -1.0;
	tmp[2] = OmgXYZ[0];
	OmgXYZ[0] = tmp[0];
	OmgXYZ[1] = tmp[1];
	OmgXYZ[2] = tmp[2];
	tmp[0] = AccXYZ[2];
	tmp[1] = AccXYZ[1] * -1.0;
	tmp[2] = AccXYZ[0];
	AccXYZ[0] = tmp[0];
	AccXYZ[1] = tmp[1];
	AccXYZ[2] = tmp[2];
}
void DFR(double* OmgXYZ, double* AccXYZ)
{
	//输入是下前右，转换成右前上
	double tmp[3] = { 0.0,0.0,0.0 };
	tmp[0] = OmgXYZ[2];
	tmp[1] = OmgXYZ[1];
	tmp[2] = OmgXYZ[0] * -1.0;
	OmgXYZ[0] = tmp[0];
	OmgXYZ[1] = tmp[1];
	OmgXYZ[2] = tmp[2];
	tmp[0] = AccXYZ[2];
	tmp[1] = AccXYZ[1];
	tmp[2] = AccXYZ[0] * -1.0;
	AccXYZ[0] = tmp[0];
	AccXYZ[1] = tmp[1];
	AccXYZ[2] = tmp[2];
}


NAVI_PHASE_RESPONSE align_all_att_externel(INTERNAL* s_IntStrct_align, NAVI_INPUT* s_Nain_align)
{
	//if (!s_IntStrct_align->SINSdata.Coarseflg)
	//{
	//	memcpy(s_IntStrct_align->SINSdata.Att, s_Nain_align->Avp0, 3 * sizeof(double));
	//	Diffusion_Att(
	//		s_IntStrct_align->SINSdata.Att, 
	//		s_IntStrct_align->SINSdata.Cnb, 
	//		s_IntStrct_align->SINSdata.Cbn, 
	//		s_IntStrct_align->SINSdata.Qnb
	//	);
	//	s_IntStrct_align->SINSdata.Coarseflg = 1;
	//}

	memcpy(s_IntStrct_align->SINSdata.Att, s_Nain_align->Avp0, 3 * sizeof(double));
	Diffusion_Att(
		s_IntStrct_align->SINSdata.Att,
		s_IntStrct_align->SINSdata.Cnb,
		s_IntStrct_align->SINSdata.Cbn,
		s_IntStrct_align->SINSdata.Qnb
	);
	s_IntStrct_align->SINSdata.Coarseflg = 1;

	memcpy(s_IntStrct_align->SINSdata.Att_CA, s_IntStrct_align->SINSdata.Att, sizeof(s_IntStrct_align->SINSdata.Att_CA));
	memcpy(s_IntStrct_align->SINSdata.Qnb_CA, s_IntStrct_align->SINSdata.Qnb, sizeof(s_IntStrct_align->SINSdata.Qnb_CA));
	memcpy(s_IntStrct_align->SINSdata.Cnb_CA, s_IntStrct_align->SINSdata.Cnb, sizeof(s_IntStrct_align->SINSdata.Cnb_CA));
	memcpy(s_IntStrct_align->SINSdata.Cbn_CA, s_IntStrct_align->SINSdata.Cbn, sizeof(s_IntStrct_align->SINSdata.Cbn_CA));

	memcpy(s_IntStrct_align->SINSdata.Att_FA, s_IntStrct_align->SINSdata.Att, sizeof(s_IntStrct_align->SINSdata.Att_FA));
	memcpy(s_IntStrct_align->SINSdata.Qnb_FA, s_IntStrct_align->SINSdata.Qnb, sizeof(s_IntStrct_align->SINSdata.Qnb_FA));
	memcpy(s_IntStrct_align->SINSdata.Cnb_FA, s_IntStrct_align->SINSdata.Cnb, sizeof(s_IntStrct_align->SINSdata.Cnb_FA));
	memcpy(s_IntStrct_align->SINSdata.Cbn_FA, s_IntStrct_align->SINSdata.Cbn, sizeof(s_IntStrct_align->SINSdata.Cbn_FA));

	memcpy(s_IntStrct_align->SINSdata.Att_no_fix, s_IntStrct_align->SINSdata.Att, sizeof(s_IntStrct_align->SINSdata.Att_no_fix));
	memcpy(s_IntStrct_align->SINSdata.Qnb_no_fix, s_IntStrct_align->SINSdata.Qnb, sizeof(s_IntStrct_align->SINSdata.Qnb_no_fix));
	memcpy(s_IntStrct_align->SINSdata.Cnb_no_fix, s_IntStrct_align->SINSdata.Cnb, sizeof(s_IntStrct_align->SINSdata.Cnb_no_fix));
	memcpy(s_IntStrct_align->SINSdata.Cbn_no_fix, s_IntStrct_align->SINSdata.Cbn, sizeof(s_IntStrct_align->SINSdata.Cbn_no_fix));
	s_IntStrct_align->SINSdata.Venu[0] = s_Nain_align->Avp0[3];
	s_IntStrct_align->SINSdata.Venu[1] = s_Nain_align->Avp0[4];
	s_IntStrct_align->SINSdata.Venu[2] = s_Nain_align->Avp0[5];
	s_IntStrct_align->SINSdata.Lat = s_Nain_align->Avp0[6];
	s_IntStrct_align->SINSdata.Lon = s_Nain_align->Avp0[7];
	s_IntStrct_align->SINSdata.Alt = s_Nain_align->Avp0[8];
	Earth(&s_IntStrct_align->eth, s_IntStrct_align->SINSdata.Venu, s_IntStrct_align->SINSdata.Lat, s_IntStrct_align->SINSdata.Alt);
	return ALIGNMENT_END;
}

NAVI_PHASE_RESPONSE align_psi_externel(INTERNAL* s_IntStrct_align, NAVI_INPUT* s_Nain_align)
{
	if (0 == s_IntStrct_align->SINSdata.Coarseflg)
	{
		s_IntStrct_align->SINSdata.Coarseflg = Leverness(s_IntStrct_align, s_Nain_align);
		if (s_IntStrct_align->SINSdata.Coarseflg)
		{
			s_IntStrct_align->SINSdata.Venu[0] = s_Nain_align->Avp0[3];
			s_IntStrct_align->SINSdata.Venu[1] = s_Nain_align->Avp0[4];
			s_IntStrct_align->SINSdata.Venu[2] = s_Nain_align->Avp0[5];
			s_IntStrct_align->SINSdata.Lat = s_Nain_align->Avp0[6];
			s_IntStrct_align->SINSdata.Lon = s_Nain_align->Avp0[7];
			s_IntStrct_align->SINSdata.Alt = s_Nain_align->Avp0[8];
			Earth(&s_IntStrct_align->eth, s_IntStrct_align->SINSdata.Venu, s_IntStrct_align->SINSdata.Lat, s_IntStrct_align->SINSdata.Alt);
			s_IntStrct_align->SINSdata.Num = 0;
		}
		return ALIGNMENT_ING;
	}
	else
	{
		s_IntStrct_align->SINSdata.Fineflg = levelness_Align(&s_IntStrct_align->LvlKfMat, s_IntStrct_align);
		if (s_IntStrct_align->SINSdata.Fineflg)
		{
			s_IntStrct_align->SINSdata.Num = 0;
			memcpy(s_IntStrct_align->SINSdata.Att_no_fix, s_IntStrct_align->SINSdata.Att, sizeof(s_IntStrct_align->SINSdata.Att_no_fix));
			memcpy(s_IntStrct_align->SINSdata.Qnb_no_fix, s_IntStrct_align->SINSdata.Qnb, sizeof(s_IntStrct_align->SINSdata.Qnb_no_fix));
			memcpy(s_IntStrct_align->SINSdata.Cnb_no_fix, s_IntStrct_align->SINSdata.Cnb, sizeof(s_IntStrct_align->SINSdata.Cnb_no_fix));
			memcpy(s_IntStrct_align->SINSdata.Cbn_no_fix, s_IntStrct_align->SINSdata.Cbn, sizeof(s_IntStrct_align->SINSdata.Cbn_no_fix));
			s_IntStrct_align->SINSdata.Venu[0] = s_Nain_align->Avp0[3];
			s_IntStrct_align->SINSdata.Venu[1] = s_Nain_align->Avp0[4];
			s_IntStrct_align->SINSdata.Venu[2] = s_Nain_align->Avp0[5];
			s_IntStrct_align->SINSdata.Lat = s_Nain_align->Avp0[6];
			s_IntStrct_align->SINSdata.Lon = s_Nain_align->Avp0[7];
			s_IntStrct_align->SINSdata.Alt = s_Nain_align->Avp0[8];
			Earth(&s_IntStrct_align->eth, s_IntStrct_align->SINSdata.Venu, s_IntStrct_align->SINSdata.Lat, s_IntStrct_align->SINSdata.Alt);
			return ALIGNMENT_END;
		}
		else
		{
			return ALIGNMENT_ING;
		}
	}
}

NAVI_PHASE_RESPONSE align_only_croase(INTERNAL* s_IntStrct_align, NAVI_INPUT* s_Nain_align)
{
	if (!s_IntStrct_align->SINSdata.Coarseflg)
	{
		s_IntStrct_align->SINSdata.Coarseflg = Coarse_Align(s_IntStrct_align, s_Nain_align);
		if (s_IntStrct_align->SINSdata.Coarseflg)
		{
			/*粗对准计算完之后，清空惯组数据计数器*/
			s_IntStrct_align->SINSdata.Num = 0;
			memcpy(s_IntStrct_align->SINSdata.Att_FA, s_IntStrct_align->SINSdata.Att, sizeof(s_IntStrct_align->SINSdata.Att_FA));
			memcpy(s_IntStrct_align->SINSdata.Qnb_FA, s_IntStrct_align->SINSdata.Qnb, sizeof(s_IntStrct_align->SINSdata.Qnb_FA));
			memcpy(s_IntStrct_align->SINSdata.Cnb_FA, s_IntStrct_align->SINSdata.Cnb, sizeof(s_IntStrct_align->SINSdata.Cnb_FA));
			memcpy(s_IntStrct_align->SINSdata.Cbn_FA, s_IntStrct_align->SINSdata.Cbn, sizeof(s_IntStrct_align->SINSdata.Cbn_FA));
			memcpy(s_IntStrct_align->SINSdata.Att_no_fix, s_IntStrct_align->SINSdata.Att, sizeof(s_IntStrct_align->SINSdata.Att_no_fix));
			memcpy(s_IntStrct_align->SINSdata.Qnb_no_fix, s_IntStrct_align->SINSdata.Qnb, sizeof(s_IntStrct_align->SINSdata.Qnb_no_fix));
			memcpy(s_IntStrct_align->SINSdata.Cnb_no_fix, s_IntStrct_align->SINSdata.Cnb, sizeof(s_IntStrct_align->SINSdata.Cnb_no_fix));
			memcpy(s_IntStrct_align->SINSdata.Cbn_no_fix, s_IntStrct_align->SINSdata.Cbn, sizeof(s_IntStrct_align->SINSdata.Cbn_no_fix));
			s_IntStrct_align->SINSdata.Venu[0] = s_Nain_align->Avp0[3];
			s_IntStrct_align->SINSdata.Venu[1] = s_Nain_align->Avp0[4];
			s_IntStrct_align->SINSdata.Venu[2] = s_Nain_align->Avp0[5];
			s_IntStrct_align->SINSdata.Lat = s_Nain_align->Avp0[6];
			s_IntStrct_align->SINSdata.Lon = s_Nain_align->Avp0[7];
			s_IntStrct_align->SINSdata.Alt = s_Nain_align->Avp0[8];
			Earth(&s_IntStrct_align->eth, s_IntStrct_align->SINSdata.Venu, s_IntStrct_align->SINSdata.Lat, s_IntStrct_align->SINSdata.Alt);
			return ALIGNMENT_END;
		}
		else
		{
			return ALIGNMENT_ING;
		}
	}
	else
	{
		return ALIGNMENT_END;
	}
}

NAVI_PHASE_RESPONSE align_croase_fine(INTERNAL* s_IntStrct_align, NAVI_INPUT* s_Nain_align)
{
	if (0 == s_IntStrct_align->SINSdata.Coarseflg)
	{
		s_IntStrct_align->SINSdata.Coarseflg = Coarse_Align(s_IntStrct_align, s_Nain_align);
		if (s_IntStrct_align->SINSdata.Coarseflg)
		{
			s_IntStrct_align->SINSdata.Num = 0;
		}
		return ALIGNMENT_ING;
	}
	else
	{
		s_IntStrct_align->SINSdata.Fineflg = Fine_Align(&s_IntStrct_align->AligKfMat, s_IntStrct_align);
		if (s_IntStrct_align->SINSdata.Fineflg)
		{
#ifdef ZNPZ_INS
			if (fabs(s_IntStrct_align->SINSdata.AccXYZ[1] - s_IntStrct_align->SINSdata.mean_acc_CA[1]) > 5.0 * s_IntStrct_align->SINSdata.sigma_acc_CA[1])
			{
				s_IntStrct_align->SINSdata.align_ending_cnt++;
				for (i = 0; i < 3; i++)
				{
					s_IntStrct_align->SINSdata.IMUData_Accumlator[i] += s_IntStrct_align->SINSdata.OmgXYZ[i];
					s_IntStrct_align->SINSdata.IMUData_Accumlator[i + 3] += s_IntStrct_align->SINSdata.AccXYZ[i];
				}
			}
			else
			{
				s_IntStrct_align->SINSdata.align_ending_cnt = 0;
				memset(s_IntStrct_align->SINSdata.IMUData_Accumlator, 0, 6 * sizeof(double));
			}
			if (s_IntStrct_align->SINSdata.align_ending_cnt > ALIG_END_CNT)
			{
				return ALIGNMENT_END;
			}
			else
			{
				return ALIGNMENT_ING;
			}
#else
#ifdef lat_is_available_in_alignment
			memcpy(s_IntStrct_align->SINSdata.Att_no_fix, s_IntStrct_align->SINSdata.Att, sizeof(s_IntStrct_align->SINSdata.Att_no_fix));
			memcpy(s_IntStrct_align->SINSdata.Qnb_no_fix, s_IntStrct_align->SINSdata.Qnb, sizeof(s_IntStrct_align->SINSdata.Qnb_no_fix));
			memcpy(s_IntStrct_align->SINSdata.Cnb_no_fix, s_IntStrct_align->SINSdata.Cnb, sizeof(s_IntStrct_align->SINSdata.Cnb_no_fix));
			memcpy(s_IntStrct_align->SINSdata.Cbn_no_fix, s_IntStrct_align->SINSdata.Cbn, sizeof(s_IntStrct_align->SINSdata.Cbn_no_fix));
			s_IntStrct_align->SINSdata.Venu[0] = s_Nain_align->Avp0[3];
			s_IntStrct_align->SINSdata.Venu[1] = s_Nain_align->Avp0[4];
			s_IntStrct_align->SINSdata.Venu[2] = s_Nain_align->Avp0[5];
			s_IntStrct_align->SINSdata.Lat = s_Nain_align->Avp0[6];
			s_IntStrct_align->SINSdata.Lon = s_Nain_align->Avp0[7];
			s_IntStrct_align->SINSdata.Alt = s_Nain_align->Avp0[8];
			Earth(&s_IntStrct_align->eth, s_IntStrct_align->SINSdata.Venu, s_IntStrct_align->SINSdata.Lat, s_IntStrct_align->SINSdata.Alt);
#endif // lat_is_available_in_alignment
			return ALIGNMENT_END;
#endif // ZNPZ_INS
		}
		else
		{
			return ALIGNMENT_ING;
		}
	}
}

NAVI_PHASE_RESPONSE align_all_att_externel_fine(INTERNAL* s_IntStrct_align, NAVI_INPUT* s_Nain_align)
{
	if (0 == s_IntStrct_align->SINSdata.Coarseflg)
	{
		s_IntStrct_align->SINSdata.Coarseflg = 1;
		if (s_IntStrct_align->SINSdata.Coarseflg)
		{
			s_IntStrct_align->SINSdata.Att[0] = s_Nain_align->Avp0[0];
			s_IntStrct_align->SINSdata.Att[1] = s_Nain_align->Avp0[1];
			s_IntStrct_align->SINSdata.Att[2] = s_Nain_align->Avp0[2];
			s_IntStrct_align->SINSdata.Venu[0] = s_Nain_align->Avp0[3];
			s_IntStrct_align->SINSdata.Venu[1] = s_Nain_align->Avp0[4];
			s_IntStrct_align->SINSdata.Venu[2] = s_Nain_align->Avp0[5];
			s_IntStrct_align->SINSdata.Lat = s_Nain_align->Avp0[6];
			s_IntStrct_align->SINSdata.Lon = s_Nain_align->Avp0[7];
			s_IntStrct_align->SINSdata.Alt = s_Nain_align->Avp0[8];
			Earth(&s_IntStrct_align->eth, s_IntStrct_align->SINSdata.Venu, s_IntStrct_align->SINSdata.Lat, s_IntStrct_align->SINSdata.Alt);
			Diffusion_Att(s_IntStrct_align->SINSdata.Att, s_IntStrct_align->SINSdata.Cnb, s_IntStrct_align->SINSdata.Cbn, s_IntStrct_align->SINSdata.Qnb);
			memcpy(s_IntStrct_align->SINSdata.Att_CA, s_IntStrct_align->SINSdata.Att, sizeof(s_IntStrct_align->SINSdata.Att_CA));
			memcpy(s_IntStrct_align->SINSdata.Qnb_CA, s_IntStrct_align->SINSdata.Qnb, sizeof(s_IntStrct_align->SINSdata.Qnb_CA));
			memcpy(s_IntStrct_align->SINSdata.Cnb_CA, s_IntStrct_align->SINSdata.Cnb, sizeof(s_IntStrct_align->SINSdata.Cnb_CA));
			memcpy(s_IntStrct_align->SINSdata.Cbn_CA, s_IntStrct_align->SINSdata.Cbn, sizeof(s_IntStrct_align->SINSdata.Cbn_CA));
			s_IntStrct_align->SINSdata.Num = 0;
		}

		return ALIGNMENT_ING;
	}
	else
	{
		s_IntStrct_align->SINSdata.Fineflg = Fine_Align(&s_IntStrct_align->AligKfMat, s_IntStrct_align);
		if (s_IntStrct_align->SINSdata.Fineflg)
		{
			memcpy(s_IntStrct_align->SINSdata.Att_no_fix, s_IntStrct_align->SINSdata.Att, sizeof(s_IntStrct_align->SINSdata.Att_no_fix));
			memcpy(s_IntStrct_align->SINSdata.Qnb_no_fix, s_IntStrct_align->SINSdata.Qnb, sizeof(s_IntStrct_align->SINSdata.Qnb_no_fix));
			memcpy(s_IntStrct_align->SINSdata.Cnb_no_fix, s_IntStrct_align->SINSdata.Cnb, sizeof(s_IntStrct_align->SINSdata.Cnb_no_fix));
			memcpy(s_IntStrct_align->SINSdata.Cbn_no_fix, s_IntStrct_align->SINSdata.Cbn, sizeof(s_IntStrct_align->SINSdata.Cbn_no_fix));
			s_IntStrct_align->SINSdata.Venu[0] = s_Nain_align->Avp0[3];
			s_IntStrct_align->SINSdata.Venu[1] = s_Nain_align->Avp0[4];
			s_IntStrct_align->SINSdata.Venu[2] = s_Nain_align->Avp0[5];
			s_IntStrct_align->SINSdata.Lat = s_Nain_align->Avp0[6];
			s_IntStrct_align->SINSdata.Lon = s_Nain_align->Avp0[7];
			s_IntStrct_align->SINSdata.Alt = s_Nain_align->Avp0[8];
			Earth(&s_IntStrct_align->eth, s_IntStrct_align->SINSdata.Venu, s_IntStrct_align->SINSdata.Lat, s_IntStrct_align->SINSdata.Alt);
			return ALIGNMENT_END;
		}
		else
		{
			return ALIGNMENT_ING;
		}
	}
}

NAVI_PHASE_RESPONSE align_transfer(INTERNAL* s_IntStrct_align, NAVI_INPUT* s_Nain_align)
{
	double tmp_phi[3] = { 0.0,0.0,0.0 };
	if (s_IntStrct_align->trans_align.active_flg)
	{
		if (s_IntStrct_align->SINSdata.Num < s_IntStrct_align->trans_align.DurNum_TA)
		{
			/*激活之后，子惯导持续计算惯性导航及传递对准时间更新*/
			sins_update(s_IntStrct_align, s_Nain_align->Avp0);
			if (!s_IntStrct_align->trans_align.start_flg)
			{
				s_IntStrct_align->trans_align.start_flg = 1;
				trans_align_kf_Init(&s_IntStrct_align->trans_align);
			}

			/*主惯导数据到来后，进行量测更新*/
			if (s_Nain_align->master.data_update_flg)
			{
				s_Nain_align->master.data_update_flg = 0;
				trans_align_kf_matrix(&s_IntStrct_align->trans_align, &s_IntStrct_align->SINSdata, &s_Nain_align->master);
				trans_align_Hk(&s_IntStrct_align->trans_align, &s_IntStrct_align->SINSdata, &s_Nain_align->master);

				Kf_timeupdate(s_IntStrct_align->trans_align.Ft,
					s_IntStrct_align->trans_align.Xk,
					s_IntStrct_align->trans_align.Pxx,
					s_IntStrct_align->trans_align.Gk,
					s_IntStrct_align->trans_align.Qk,
					TA_DX, TA_DZ);
				
				s_IntStrct_align->trans_align.matrix_inv_flg = Kf_measupdate(s_IntStrct_align->trans_align.Xk,
																			 s_IntStrct_align->trans_align.Pxx,
																			 s_IntStrct_align->trans_align.Rk,
																			 s_IntStrct_align->trans_align.Hk,
																			 s_IntStrct_align->trans_align.Kk,
																			 s_IntStrct_align->trans_align.Zk,
																			 TA_DX, TA_DZ);
				if (s_IntStrct_align->trans_align.matrix_inv_flg)
				{
					/*姿态误差修正*/
					tmp_phi[0] = s_IntStrct_align->trans_align.Xk[0] * SINS_COEF_FB;
					tmp_phi[1] = s_IntStrct_align->trans_align.Xk[1] * SINS_COEF_FB;
					tmp_phi[2] = s_IntStrct_align->trans_align.Xk[2] * SINS_COEF_FB;
					qdelphi(s_IntStrct_align->SINSdata.Qnb, tmp_phi);
					Diffusion_Qnb(
						s_IntStrct_align->SINSdata.Qnb, 
						s_IntStrct_align->SINSdata.Cnb, 
						s_IntStrct_align->SINSdata.Cbn, 
						s_IntStrct_align->SINSdata.Att
					);
					q2rv(s_IntStrct_align->trans_align.rv_slave, s_IntStrct_align->SINSdata.Qnb); //根据子惯导姿态计算当前的等效旋转矢量
					s_IntStrct_align->trans_align.Xk[0] = (1.0 - SINS_COEF_FB) * s_IntStrct_align->trans_align.Xk[0];
					s_IntStrct_align->trans_align.Xk[1] = (1.0 - SINS_COEF_FB) * s_IntStrct_align->trans_align.Xk[1];
					s_IntStrct_align->trans_align.Xk[2] = (1.0 - SINS_COEF_FB) * s_IntStrct_align->trans_align.Xk[2];

					/*速度误差修正*/
					s_IntStrct_align->SINSdata.Venu[0] -= s_IntStrct_align->trans_align.Xk[3] * SINS_COEF_FB;
					s_IntStrct_align->SINSdata.Venu[1] -= s_IntStrct_align->trans_align.Xk[4] * SINS_COEF_FB;
					s_IntStrct_align->SINSdata.Venu[2] -= s_IntStrct_align->trans_align.Xk[5] * SINS_COEF_FB;
					s_IntStrct_align->trans_align.Xk[3] *= (1.0 - SINS_COEF_FB);
					s_IntStrct_align->trans_align.Xk[4] *= (1.0 - SINS_COEF_FB);
					s_IntStrct_align->trans_align.Xk[5] *= (1.0 - SINS_COEF_FB);

					//s_IntStrct_align->SINSdata.Inseb[0] += s_IntStrct_align->NaviKfMat.Xk[9] * SINS_COEF_FB;
					//s_IntStrct_align->SINSdata.Inseb[1] += s_IntStrct_align->NaviKfMat.Xk[10] * SINS_COEF_FB;
					//s_IntStrct_align->SINSdata.Inseb[2] += s_IntStrct_align->NaviKfMat.Xk[11] * SINS_COEF_FB;
					//s_IntStrct_align->SINSdata.Insdb[0] += s_IntStrct_align->NaviKfMat.Xk[12] * SINS_COEF_FB;
					//s_IntStrct_align->SINSdata.Insdb[1] += s_IntStrct_align->NaviKfMat.Xk[13] * SINS_COEF_FB;
					//s_IntStrct_align->SINSdata.Insdb[2] += s_IntStrct_align->NaviKfMat.Xk[14] * SINS_COEF_FB;
					//for (i = 3; i < NAVI_KF_DX; i++)
					//{
					//	s_IntStrct_fix->NaviKfMat.Xk[i] = (1.0 - SINS_COEF_FB) * s_IntStrct_fix->NaviKfMat.Xk[i];
					//}

#ifdef Test
					memcpy(TA_Xk, s_IntStrct_align->trans_align.Xk, sizeof(TA_Xk));
					TA_PxxDiag[0]  = s_IntStrct_align->trans_align.Pxx[0];
					TA_PxxDiag[1]  = s_IntStrct_align->trans_align.Pxx[16];
					TA_PxxDiag[2]  = s_IntStrct_align->trans_align.Pxx[32];
					TA_PxxDiag[3]  = s_IntStrct_align->trans_align.Pxx[48];
					TA_PxxDiag[4]  = s_IntStrct_align->trans_align.Pxx[64];
					TA_PxxDiag[5]  = s_IntStrct_align->trans_align.Pxx[80];
					TA_PxxDiag[6]  = s_IntStrct_align->trans_align.Pxx[96];
					TA_PxxDiag[7]  = s_IntStrct_align->trans_align.Pxx[112];
					TA_PxxDiag[8]  = s_IntStrct_align->trans_align.Pxx[128];
					TA_PxxDiag[9]  = s_IntStrct_align->trans_align.Pxx[144];
					TA_PxxDiag[10] = s_IntStrct_align->trans_align.Pxx[160];
					TA_PxxDiag[11] = s_IntStrct_align->trans_align.Pxx[176];
					TA_PxxDiag[12] = s_IntStrct_align->trans_align.Pxx[192];
					TA_PxxDiag[13] = s_IntStrct_align->trans_align.Pxx[208];
					TA_PxxDiag[14] = s_IntStrct_align->trans_align.Pxx[224];
#endif // Test
					/*正在对准*/
					return ALIGNMENT_ING;
				}
				else
				{
					s_Nain_align->Avp0[0] = s_Nain_align->master.att_enu2rfu_312[0];
					s_Nain_align->Avp0[1] = s_Nain_align->master.att_enu2rfu_312[1];
					s_Nain_align->Avp0[2] = s_Nain_align->master.att_enu2rfu_312[2];
					s_Nain_align->Avp0[3] = s_Nain_align->master.Venu[0];
					s_Nain_align->Avp0[4] = s_Nain_align->master.Venu[1];
					s_Nain_align->Avp0[5] = s_Nain_align->master.Venu[2];
					s_Nain_align->Avp0[6] = s_Nain_align->master.lat;
					s_Nain_align->Avp0[7] = s_Nain_align->master.lon;
					s_Nain_align->Avp0[8] = s_Nain_align->master.alt;
					memcpy(s_IntStrct_align->SINSdata.Att, s_Nain_align->Avp0, 3 * sizeof(double));
					Diffusion_Att(
						s_IntStrct_align->SINSdata.Att, 
						s_IntStrct_align->SINSdata.Cnb, 
						s_IntStrct_align->SINSdata.Cbn, 
						s_IntStrct_align->SINSdata.Qnb
					);
					s_IntStrct_align->trans_align.start_flg = 0;
				}
			}
			else
			{

			}
		}
		else
		{
			/*对准保持*/

			/*对准完成*/
			s_IntStrct_align->SINSdata.Num = 0;
			s_IntStrct_align->SINSdata.Num_SINS = 0;
			s_IntStrct_align->SINSdata.Coarseflg = 1;
			s_IntStrct_align->SINSdata.Fineflg = 1;
			return ALIGNMENT_END;
		}
	}
	else
	{
		/*未激活*/
		if (s_Nain_align->master.data_update_flg)
		{
			s_Nain_align->master.data_update_flg = 0;
			/*主惯导来数据*/
			s_Nain_align->Avp0[0] = s_Nain_align->master.att_enu2rfu_312[0];
			s_Nain_align->Avp0[1] = s_Nain_align->master.att_enu2rfu_312[1];
			s_Nain_align->Avp0[2] = s_Nain_align->master.att_enu2rfu_312[2];
			s_Nain_align->Avp0[3] = s_Nain_align->master.Venu[0];
			s_Nain_align->Avp0[4] = s_Nain_align->master.Venu[1];
			s_Nain_align->Avp0[5] = s_Nain_align->master.Venu[2];
			s_Nain_align->Avp0[6] = s_Nain_align->master.lat;
			s_Nain_align->Avp0[7] = s_Nain_align->master.lon;
			s_Nain_align->Avp0[8] = s_Nain_align->master.alt;
			memcpy(s_IntStrct_align->SINSdata.Att_CA, s_Nain_align->Avp0, 3 * sizeof(double));
			memcpy(s_IntStrct_align->SINSdata.Att_FA, s_Nain_align->Avp0, 3 * sizeof(double));
			Diffusion_Att(
				s_IntStrct_align->SINSdata.Att_CA, 
				s_IntStrct_align->SINSdata.Cnb_CA, 
				s_IntStrct_align->SINSdata.Cbn_CA, 
				s_IntStrct_align->SINSdata.Qnb_CA
			);
			Diffusion_Att(
				s_IntStrct_align->SINSdata.Att_FA,
				s_IntStrct_align->SINSdata.Cnb_FA,
				s_IntStrct_align->SINSdata.Cbn_FA,
				s_IntStrct_align->SINSdata.Qnb_FA
			);
			sins_update(s_IntStrct_align, s_Nain_align->Avp0); /*启动惯性导航*/
			s_IntStrct_align->trans_align.active_flg = 1;
			/*传递对准激活后计算主惯导相关信息*/
			trans_align_kf_matrix(&s_IntStrct_align->trans_align, &s_IntStrct_align->SINSdata, &s_Nain_align->master);
			trans_align_Hk(&s_IntStrct_align->trans_align, &s_IntStrct_align->SINSdata, &s_Nain_align->master);
			/*主惯导第一包数据*/
			return WAITTING_MASTER;
		}
		else
		{
			/*主惯导没来数据*/
			return WAITTING_MASTER;
		}
	}

	s_IntStrct_align->trans_align.master_data_cnt++;
	if (0xFFFFFFFF == s_IntStrct_align->trans_align.master_data_cnt)
	{
		/*reset*/
		s_IntStrct_align->trans_align.master_data_cnt = 0x00000002;
	}
	return ALIGNMENT_ING;
}

void integral_navigation_time_update(NAVI_INPUT* s_Nain_int_navi, INTERNAL* s_IntStrct_int_navi)
{
	if ((0 == s_IntStrct_int_navi->SINSdata.Num_SINS) || ((INAV_FOU != s_Nain_int_navi->phase_command))) return;

	/*首次计算初始化或重启*/
	if (!s_IntStrct_int_navi->NaviKfMat.STR_flg)
	{
		navi_kf_Init(&s_IntStrct_int_navi->NaviKfMat);
		s_IntStrct_int_navi->NaviKfMat.STR_flg = 1;
	}
	/*组合导航矩阵构造*/
	NaviKf_Matrix(&s_IntStrct_int_navi->NaviKfMat, &s_IntStrct_int_navi->SINSdata, &s_IntStrct_int_navi->eth);
	/*卡尔曼滤波时间更新*/
	s_IntStrct_int_navi->NaviKfMat.kalman_gapping_time += s_IntStrct_int_navi->NaviKfMat.ntstu;
	Kf_timeupdate(s_IntStrct_int_navi->NaviKfMat.Ft, s_IntStrct_int_navi->NaviKfMat.Xk, s_IntStrct_int_navi->NaviKfMat.Pxx,
		s_IntStrct_int_navi->NaviKfMat.Gk, s_IntStrct_int_navi->NaviKfMat.Qk, NAVI_KF_DX, NAVI_KF_DZ);

	/*当计时器超过设定的时间阈值NAVI_ONLY_TIMEUPDATA_TIME_L后，表示长时间未产生修正量，
	进一步判断若在时间阈值NAVI_ONLY_TIMEUPDATA_TIME_R以内则进行热重启(恢复至最后一次修正后的状态)*/
	if ((s_IntStrct_int_navi->NaviKfMat.kalman_gapping_time > NAVI_ONLY_TIMEUPDATA_L)
		&& (s_IntStrct_int_navi->NaviKfMat.kalman_gapping_time < NAVI_ONLY_TIMEUPDATA_R))
	{
		/*根据最后一次成功修正后记录的状态和方差，在这个基础上进行热重启*/
		memcpy(s_IntStrct_int_navi->NaviKfMat.Xk, s_IntStrct_int_navi->NaviKfMat.Xk_latest, sizeof(s_IntStrct_int_navi->NaviKfMat.Xk));
		memcpy(s_IntStrct_int_navi->NaviKfMat.Pxx, s_IntStrct_int_navi->NaviKfMat.Pxx_latest, sizeof(s_IntStrct_int_navi->NaviKfMat.Pxx));
		//s_IntStrct_int_navi->NaviKfMat.Error_Code = TIME_ONLY_HOT_RESET;
	}

	/*若在时阈值NAVI_ONLY_TIMEUPDATA_TIME_R以外，则进行冷重启*/
	if (s_IntStrct_int_navi->NaviKfMat.kalman_gapping_time > NAVI_ONLY_TIMEUPDATA_R)
	{
		s_IntStrct_int_navi->NaviKfMat.STR_flg = 0;
		//s_IntStrct_int_navi->NaviKfMat.Error_Code = TIME_ONLY_COLD_RESET;
	}

#ifdef Test
	memcpy(NaviKf_Xk, s_IntStrct_int_navi->NaviKfMat.Xk, NAVI_KF_DX * sizeof(double));
	NaviKf_PxxDiag[0] = s_IntStrct_int_navi->NaviKfMat.Pxx[0];
	NaviKf_PxxDiag[1] = s_IntStrct_int_navi->NaviKfMat.Pxx[16];
	NaviKf_PxxDiag[2] = s_IntStrct_int_navi->NaviKfMat.Pxx[32];
	NaviKf_PxxDiag[3] = s_IntStrct_int_navi->NaviKfMat.Pxx[48];
	NaviKf_PxxDiag[4] = s_IntStrct_int_navi->NaviKfMat.Pxx[64];
	NaviKf_PxxDiag[5] = s_IntStrct_int_navi->NaviKfMat.Pxx[80];
	NaviKf_PxxDiag[6] = s_IntStrct_int_navi->NaviKfMat.Pxx[96];
	NaviKf_PxxDiag[7] = s_IntStrct_int_navi->NaviKfMat.Pxx[112];
	NaviKf_PxxDiag[8] = s_IntStrct_int_navi->NaviKfMat.Pxx[128];
	NaviKf_PxxDiag[9] = s_IntStrct_int_navi->NaviKfMat.Pxx[144];
	NaviKf_PxxDiag[10] = s_IntStrct_int_navi->NaviKfMat.Pxx[160];
	NaviKf_PxxDiag[11] = s_IntStrct_int_navi->NaviKfMat.Pxx[176];
	NaviKf_PxxDiag[12] = s_IntStrct_int_navi->NaviKfMat.Pxx[192];
	NaviKf_PxxDiag[13] = s_IntStrct_int_navi->NaviKfMat.Pxx[208];
	NaviKf_PxxDiag[14] = s_IntStrct_int_navi->NaviKfMat.Pxx[224];
#endif // Test
}

void integral_navigation_measurement_update(NAVI_INPUT* s_Nain_int_navi, INTERNAL* s_IntStrct_int_navi)
{
	bool_t kalman_switch = 0;
	unsigned char Pxx_over_max_cnt = 0;
	unsigned int i = 0;
	double current_time = 0.0, Pulse_Data_Duration = 0.0;
	const bool_t pulse_flg_valid = s_Nain_int_navi ? s_Nain_int_navi->Gnss.Pulse_flg : 0;

	if ((0 == s_IntStrct_int_navi->SINSdata.Num_SINS) || (NULL == s_Nain_int_navi) || (NULL == s_IntStrct_int_navi) || ((INAV_FOU != s_Nain_int_navi->phase_command))) return;
	current_time = (double)s_IntStrct_int_navi->SINSdata.Num * s_IntStrct_int_navi->SINSdata.nts;

	/*脉冲到来时刻*/
	if (s_Nain_int_navi->Gnss.Pulse_flg)
	{
		s_Nain_int_navi->Gnss.Pulse_flg = 0;
		s_IntStrct_int_navi->NaviKfMat.Pulse_Cnt++;
		s_IntStrct_int_navi->NaviKfMat.Pulse_Cycle_Count = 0;
		if (s_IntStrct_int_navi->NaviKfMat.Pulse_Cnt > 999999)
		{
			s_IntStrct_int_navi->NaviKfMat.Pulse_Cnt = 999;
		}
		/**
		* 功能：脉冲信号的连续性判断，并且一直保存上个脉冲和当前脉冲到来时刻的惯性导航速度及位置
		* current_time：表示当前脉冲到来时刻的时间值
		* NaviKfMat.Pluse_time：表示的是上一个脉冲到来的时刻的时间值
		* NaviKfMat.ntsmu：表示量测更新时间，即卫导接收机数据周期
		*/
		if ((1.1 * s_IntStrct_int_navi->NaviKfMat.ntsmu > (current_time - s_IntStrct_int_navi->NaviKfMat.Pluse_time))
			&& (0.9 * s_IntStrct_int_navi->NaviKfMat.ntsmu < (current_time - s_IntStrct_int_navi->NaviKfMat.Pluse_time))
			&& (1 < s_IntStrct_int_navi->NaviKfMat.Pulse_Cnt))
		{
			s_IntStrct_int_navi->NaviKfMat.Continuous_Pulseflg = 1;
		}
		else
		{
			s_IntStrct_int_navi->NaviKfMat.Continuous_Pulseflg = 0;
		}

		s_IntStrct_int_navi->NaviKfMat.Pluse_time = current_time;
		if (s_IntStrct_int_navi->NaviKfMat.Continuous_Pulseflg)
		{
			memcpy(s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Last, s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now, 6 * sizeof(double));
		}

		/*脉冲到来时刻，保存当前惯性导航的速度及位置*/
		s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[0] = s_IntStrct_int_navi->SINSdata.Venu[0];
		s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[1] = s_IntStrct_int_navi->SINSdata.Venu[1];
		s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[2] = s_IntStrct_int_navi->SINSdata.Venu[2];
		s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[3] = s_IntStrct_int_navi->SINSdata.Lat;
		s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[4] = s_IntStrct_int_navi->SINSdata.Lon;
		s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[5] = s_IntStrct_int_navi->SINSdata.Alt;
	}

	/*数据到来时刻*/
	if (s_Nain_int_navi->Gnss.Data_flg)
	{
		const bool_t data_flg_valid = s_Nain_int_navi->Gnss.Data_flg;
		s_Nain_int_navi->Gnss.Data_flg = 0;
		s_IntStrct_int_navi->NaviKfMat.Data_Cnt++;
		s_IntStrct_int_navi->NaviKfMat.Data_Cycle_Count = 0;
		if (s_IntStrct_int_navi->NaviKfMat.Pulse_Cnt >= 1)
		{
			Pulse_Data_Duration = current_time - s_IntStrct_int_navi->NaviKfMat.Pluse_time;/*数据时刻和脉冲时刻的间隔*/
		}
		else
		{
			Pulse_Data_Duration = -1.0;
		}

		//保证数据和脉冲是对应的，避免出现“某周期的脉冲对应非本周期数据”的情况
		if ((Pulse_Data_Duration >= 0) && (Pulse_Data_Duration < s_IntStrct_int_navi->NaviKfMat.ntsmu))
		{
			/*卫星导航数据有效性判断*/
			if ((s_Nain_int_navi->Gnss.H_dop < NAVI_DOP_TH)
				&& (s_Nain_int_navi->Gnss.V_dop < NAVI_DOP_TH)
				&& (s_Nain_int_navi->Gnss.P_dop < NAVI_DOP_TH)
				&& (s_Nain_int_navi->Gnss.SatsNum >= NAVI_SATNUM_TH)
				&& (s_Nain_int_navi->Gnss.LCT_flg)
				&& (pulse_flg_valid)
				&& (data_flg_valid)
				&& (!s_IntStrct_int_navi->NaviKfMat.clock_abnormal))
			{
				s_Nain_int_navi->Gnss.LCT_flg = 0;
				s_IntStrct_int_navi->NaviKfMat.LCT_Cnt++;
				s_IntStrct_int_navi->NaviKfMat.LCT_Flg_Cycle_Count = 0;
				if (s_IntStrct_int_navi->NaviKfMat.Data_Cnt > 999999)
				{
					s_IntStrct_int_navi->NaviKfMat.Data_Cnt = 999;
				}
				/**
				* 功能：数据信号的连续性判断，并且保存上包和现包卫星导航的速度及位置
				* current_time：表示当前数据到来时刻的时间值
				* NaviKfMat.Data_time：表示的是上一个数据到来的时刻的时间值
				* NaviKfMat.ntsmu：表示量测更新时间，即卫导接收机数据周期
				*/
				if ((1.1 * s_IntStrct_int_navi->NaviKfMat.ntsmu > (current_time - s_IntStrct_int_navi->NaviKfMat.Data_time))
					&& (0.9 * s_IntStrct_int_navi->NaviKfMat.ntsmu < (current_time - s_IntStrct_int_navi->NaviKfMat.Data_time))
					&& (1 < s_IntStrct_int_navi->NaviKfMat.Data_Cnt))
				{
					s_IntStrct_int_navi->NaviKfMat.Continuous_Dataflg = 1;
				}
				else
				{
					s_IntStrct_int_navi->NaviKfMat.Continuous_Dataflg = 0;
				}
				s_IntStrct_int_navi->NaviKfMat.Data_time = current_time;
				if (s_IntStrct_int_navi->NaviKfMat.Continuous_Dataflg)
				{
					memcpy(s_IntStrct_int_navi->NaviKfMat.GPS_Last, s_IntStrct_int_navi->NaviKfMat.GPS_Now, 6 * sizeof(double));
				}
				s_IntStrct_int_navi->gps_data_process_function(
					s_Nain_int_navi->Gnss.Gps_Pos,
					s_Nain_int_navi->Gnss.Gps_Vel,
					s_IntStrct_int_navi->NaviKfMat.GPS_Now
				);
				/**
				* 功能：卫星导航数据有效性判断
				* Effective_flg[0]：表示前一包卫导速度位置跟对应的惯性导航速度位置对比出的有效性（全量对比）
				* Effective_flg[1]：表示两包卫导速度位置的增量跟对应的惯性导航速度位置的增量对比出的有效性（增量对比）
				* Effective_flg[2]：表示当前包卫导速度位置跟对应的惯性导航速度位置对比出的有效性（全量对比）
				*/
				s_IntStrct_int_navi->NaviKfMat.Effective_flg[0] = 0;
				s_IntStrct_int_navi->NaviKfMat.Effective_flg[1] = 0;
				s_IntStrct_int_navi->NaviKfMat.Effective_flg[2] = 0;
				if (s_IntStrct_int_navi->NaviKfMat.Continuous_Dataflg && s_IntStrct_int_navi->NaviKfMat.Continuous_Pulseflg)
				{
					/*如果脉冲和数据都是连续状态，可进行三个有效标志的计算*/
					for (i = 0; i < 6; i++)
					{
						s_IntStrct_int_navi->NaviKfMat.GPS_Delt[i] = s_IntStrct_int_navi->NaviKfMat.GPS_Now[i] - s_IntStrct_int_navi->NaviKfMat.GPS_Last[i];
						s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Delt[i] = s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[i] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Last[i];
					}
					s_IntStrct_int_navi->NaviKfMat.Effective_flg[0] = JudgeEff_FULL(s_IntStrct_int_navi->NaviKfMat.GPS_Last, s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Last);
					s_IntStrct_int_navi->NaviKfMat.Effective_flg[1] = JudgeEff_DELTA(s_IntStrct_int_navi->NaviKfMat.GPS_Delt, s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Delt);
					s_IntStrct_int_navi->NaviKfMat.Effective_flg[2] = JudgeEff_FULL(s_IntStrct_int_navi->NaviKfMat.GPS_Now, s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now);
#ifdef Test
					s_IntStrct_int_navi->NaviKfMat.Delt_last[0] = (s_IntStrct_int_navi->NaviKfMat.GPS_Last[0] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Last[0]);
					s_IntStrct_int_navi->NaviKfMat.Delt_last[1] = (s_IntStrct_int_navi->NaviKfMat.GPS_Last[1] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Last[1]);
					s_IntStrct_int_navi->NaviKfMat.Delt_last[2] = (s_IntStrct_int_navi->NaviKfMat.GPS_Last[2] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Last[2]);
					s_IntStrct_int_navi->NaviKfMat.Delt_last[3] = (s_IntStrct_int_navi->NaviKfMat.GPS_Last[3] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Last[3]) * NAVI_GLVRE;
					s_IntStrct_int_navi->NaviKfMat.Delt_last[4] = (s_IntStrct_int_navi->NaviKfMat.GPS_Last[4] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Last[4]) * NAVI_GLVRE;
					s_IntStrct_int_navi->NaviKfMat.Delt_last[5] = (s_IntStrct_int_navi->NaviKfMat.GPS_Last[5] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Last[5]);

					s_IntStrct_int_navi->NaviKfMat.Delt_now[0] = (s_IntStrct_int_navi->NaviKfMat.GPS_Now[0] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[0]);
					s_IntStrct_int_navi->NaviKfMat.Delt_now[1] = (s_IntStrct_int_navi->NaviKfMat.GPS_Now[1] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[1]);
					s_IntStrct_int_navi->NaviKfMat.Delt_now[2] = (s_IntStrct_int_navi->NaviKfMat.GPS_Now[2] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[2]);
					s_IntStrct_int_navi->NaviKfMat.Delt_now[3] = (s_IntStrct_int_navi->NaviKfMat.GPS_Now[3] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[3]) * NAVI_GLVRE;
					s_IntStrct_int_navi->NaviKfMat.Delt_now[4] = (s_IntStrct_int_navi->NaviKfMat.GPS_Now[4] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[4]) * NAVI_GLVRE;
					s_IntStrct_int_navi->NaviKfMat.Delt_now[5] = (s_IntStrct_int_navi->NaviKfMat.GPS_Now[5] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[5]);

					s_IntStrct_int_navi->NaviKfMat.Delt_delt[0] = (s_IntStrct_int_navi->NaviKfMat.GPS_Delt[0] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Delt[0]);
					s_IntStrct_int_navi->NaviKfMat.Delt_delt[1] = (s_IntStrct_int_navi->NaviKfMat.GPS_Delt[1] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Delt[1]);
					s_IntStrct_int_navi->NaviKfMat.Delt_delt[2] = (s_IntStrct_int_navi->NaviKfMat.GPS_Delt[2] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Delt[2]);
					s_IntStrct_int_navi->NaviKfMat.Delt_delt[3] = (s_IntStrct_int_navi->NaviKfMat.GPS_Delt[3] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Delt[3]) * NAVI_GLVRE;
					s_IntStrct_int_navi->NaviKfMat.Delt_delt[4] = (s_IntStrct_int_navi->NaviKfMat.GPS_Delt[4] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Delt[4]) * NAVI_GLVRE;
					s_IntStrct_int_navi->NaviKfMat.Delt_delt[5] = (s_IntStrct_int_navi->NaviKfMat.GPS_Delt[5] - s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Delt[5]);
#endif // Test
				}
				else
				{
					/*否则，只进行Effective_flg[2]的计算，即只进行当前包数据的有效性判断*/
					s_IntStrct_int_navi->NaviKfMat.Effective_flg[2] = JudgeEff_FULL(s_IntStrct_int_navi->NaviKfMat.GPS_Now, s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now);
				}

				/**
				*1分支：当前包数据有效--首先把数据无效计数置零，然后看kalman滤波是不是启动了
				*0分支：当前包数据无效--关闭kalman滤波开关，无效计数增加，kalman滤波连续性计数清零，最后给出短时无效或者长时无效的标志
				*/
				if (s_IntStrct_int_navi->NaviKfMat.Effective_flg[2])
				{
					/**
					*1分支：上一拍在算kalman滤波那就继续算；或者处于短时无效期间也继续算
					*0分支：上一拍没有计算kalman滤波
					*/
					if ((0 < s_IntStrct_int_navi->NaviKfMat.Kalman_continuous_Cnt) || ((GPS_SHORT_TERM_LOSS == s_IntStrct_int_navi->NaviKfMat.Error_Code) && (0 != s_IntStrct_int_navi->NaviKfMat.Kalman_total_Cnt)))
					{
						/**
						* 为了增强卡尔曼滤波的动态敏感性，增加方差矩阵的动态重启功能
						* 当量测更新稳定进行了一段时间之后，将方差矩阵恢复至初值状态*/
						if (s_IntStrct_int_navi->NaviKfMat.reset_dynamic)
						{
							s_IntStrct_int_navi->NaviKfMat.reset_dynamic = 0;
							navi_kf_Pxx_Init_dynamic(&s_IntStrct_int_navi->NaviKfMat);
						}
						kalman_switch = 1;
						s_IntStrct_int_navi->NaviKfMat.GPSData_abnormalCnt = 0;
					}
					else
					{	/*如果上一周期没有算卡尔曼滤波，那就表示：
						* 1，这一拍数据是第一包有效数据
						* 2，有效数据中断过
						* 这种情况下，就需要判断上一拍数据的有效性Effective_flg[0]以及两拍连续数据增量的有效性Effective_flg[1]*/
						if (s_IntStrct_int_navi->NaviKfMat.Effective_flg[0] && s_IntStrct_int_navi->NaviKfMat.Effective_flg[1])
						{	/*满足，就开启卡尔曼滤波*/
							kalman_switch = 1;
							s_IntStrct_int_navi->NaviKfMat.GPSData_abnormalCnt = 0;
							s_IntStrct_int_navi->NaviKfMat.Cover_flg = 1;
							Matrix_Sub(6, 1, s_IntStrct_int_navi->NaviKfMat.GPS_Now, s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now, s_IntStrct_int_navi->NaviKfMat.Delt_Cover);
							s_IntStrct_int_navi->NaviKfMat.Delt_Cover[0] /= NAVI_COVER_STEPS;
							s_IntStrct_int_navi->NaviKfMat.Delt_Cover[1] /= NAVI_COVER_STEPS;
							s_IntStrct_int_navi->NaviKfMat.Delt_Cover[2] /= NAVI_COVER_STEPS;
							s_IntStrct_int_navi->NaviKfMat.Delt_Cover[3] /= NAVI_COVER_STEPS;
							s_IntStrct_int_navi->NaviKfMat.Delt_Cover[4] /= NAVI_COVER_STEPS;
							s_IntStrct_int_navi->NaviKfMat.Delt_Cover[5] /= NAVI_COVER_STEPS;
							/*本次卡尔曼滤波的量测为零，因为已经产生修正量Delt_Cover了*/
							memcpy(s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now, s_IntStrct_int_navi->NaviKfMat.GPS_Now, sizeof(s_IntStrct_int_navi->NaviKfMat.GPS_Now));
						}
						else
						{	/*不满足，就继续不算*/
							kalman_switch = 0;
						}
					}
				}
				else
				{
					/*当前拍数据无效*/
					kalman_switch = 0;
					s_IntStrct_int_navi->NaviKfMat.GPSData_abnormalCnt++;
					s_IntStrct_int_navi->NaviKfMat.Kalman_continuous_Cnt = 0;
					if (1 <= s_IntStrct_int_navi->NaviKfMat.GPSData_abnormalCnt)
					{
						if (NAVI_GNSS_LONG_TERM_CNT <= s_IntStrct_int_navi->NaviKfMat.GPSData_abnormalCnt)
						{
							if (200 < s_IntStrct_int_navi->NaviKfMat.GPSData_abnormalCnt)
							{
								/*防止计数器溢出*/
								s_IntStrct_int_navi->NaviKfMat.GPSData_abnormalCnt = 66;
							}
							s_IntStrct_int_navi->NaviKfMat.Error_Code = GPS_LONG_TERM_LOSS;/*卫星导航数据长时无效，无效次数大于10次*/
						}
						else
						{
							s_IntStrct_int_navi->NaviKfMat.Error_Code = GPS_SHORT_TERM_LOSS;/*卫星导航数据短时无效，无效次数小于10次*/
						}
					}
				}

				/*kalman滤波开关*/
				if (kalman_switch)
				{
					kalman_switch = 0;
					s_IntStrct_int_navi->NaviKfMat.Kalman_continuous_Cnt++;
					s_IntStrct_int_navi->NaviKfMat.Kalman_total_Cnt++;
					if (1 == s_IntStrct_int_navi->NaviKfMat.Kalman_total_Cnt)
					{
						s_IntStrct_int_navi->NaviKfMat.Error_Code = SINS_GNSS_PROCESSING;/*组合导航状态标识*/
					}
					else
					{
						if (1 == s_IntStrct_int_navi->NaviKfMat.Kalman_continuous_Cnt)
						{
							s_IntStrct_int_navi->NaviKfMat.Error_Code = SINS_GPS_RESET;/*重新组合状态标识*/
						}
					}
					/*产生量测量，如果是刚开始组合的或者重新组合的，由于进行过数据覆盖操作，这时的量测数据为0*/
					cros(s_IntStrct_int_navi->SINSdata.OmgXYZ, s_IntStrct_int_navi->NaviKfMat.level_arm_reciver, s_IntStrct_int_navi->NaviKfMat.Vel_b_level_arm_reciver);
#ifdef ONLY_POS
					s_IntStrct_int_navi->NaviKfMat.Zk[0] = (s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[3] - s_IntStrct_int_navi->NaviKfMat.GPS_Now[3]) * NAVI_SCALE_LATLON;
					s_IntStrct_int_navi->NaviKfMat.Zk[1] = (s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[4] - s_IntStrct_int_navi->NaviKfMat.GPS_Now[4]) * NAVI_SCALE_LATLON;
					s_IntStrct_int_navi->NaviKfMat.Zk[2] = s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[5] - s_IntStrct_int_navi->NaviKfMat.GPS_Now[5];
#endif

#ifdef ONLY_VEL
					s_IntStrct_int_navi->NaviKfMat.Zk[0] = s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[0] - s_IntStrct_int_navi->NaviKfMat.GPS_Now[0];
					s_IntStrct_int_navi->NaviKfMat.Zk[1] = s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[1] - s_IntStrct_int_navi->NaviKfMat.GPS_Now[1];
					s_IntStrct_int_navi->NaviKfMat.Zk[2] = s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[2] - s_IntStrct_int_navi->NaviKfMat.GPS_Now[2];
#endif

#ifdef VEL_AND_POS
					s_IntStrct_int_navi->NaviKfMat.Zk[0] = s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[0] - s_IntStrct_int_navi->NaviKfMat.GPS_Now[0];
					s_IntStrct_int_navi->NaviKfMat.Zk[1] = s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[1] - s_IntStrct_int_navi->NaviKfMat.GPS_Now[1];
					s_IntStrct_int_navi->NaviKfMat.Zk[2] = s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[2] - s_IntStrct_int_navi->NaviKfMat.GPS_Now[2];
					s_IntStrct_int_navi->NaviKfMat.Zk[3] = (s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[3] - s_IntStrct_int_navi->NaviKfMat.GPS_Now[3]) * NAVI_SCALE_LATLON;
					s_IntStrct_int_navi->NaviKfMat.Zk[4] = (s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[4] - s_IntStrct_int_navi->NaviKfMat.GPS_Now[4]) * NAVI_SCALE_LATLON;
					s_IntStrct_int_navi->NaviKfMat.Zk[5] = s_IntStrct_int_navi->NaviKfMat.Pulse_SINS_Now[5] - s_IntStrct_int_navi->NaviKfMat.GPS_Now[5];
#endif
					s_IntStrct_int_navi->NaviKfMat.Inv_flg = Kf_measupdate(s_IntStrct_int_navi->NaviKfMat.Xk, s_IntStrct_int_navi->NaviKfMat.Pxx, s_IntStrct_int_navi->NaviKfMat.Rk,
						s_IntStrct_int_navi->NaviKfMat.Hk, s_IntStrct_int_navi->NaviKfMat.Kk, s_IntStrct_int_navi->NaviKfMat.Zk, NAVI_KF_DX, NAVI_KF_DZ);

					/**
					*1分支：滤波可逆（正常），进一步进行修正量有效性判断及限幅
					*0分支：滤波不可逆（异常），标志置位，滤波重启*/
#ifdef Test
					//if (6 == flg_fhase)
					//{
					//	s_IntStrct_int_navi->NaviKfMat.Inv_flg = 0;
					//}
#endif // Test
					if (s_IntStrct_int_navi->NaviKfMat.Inv_flg)
					{
#ifdef Test
						//double Xk_tsting[NAVI_KF_DX] = { 0.0 };
						//double Pxx_tsting[NAVI_KF_DX * NAVI_KF_DX] = { 0.0 };
						//memcpy(Xk_tsting, s_IntStrct_int_navi->NaviKfMat.Xk, sizeof(NaviKf_Xk));
						//memcpy(Pxx_tsting, s_IntStrct_int_navi->NaviKfMat.Pxx, sizeof(Pxx_tsting));
						//if (1 == flg_fhase)
						//{
						//	s_IntStrct_int_navi->NaviKfMat.Xk[0] = NAVI_ATT_FIX_LIM * 2.0;
						//	s_IntStrct_int_navi->NaviKfMat.Xk[1] = NAVI_ATT_FIX_LIM * 2.0;
						//	s_IntStrct_int_navi->NaviKfMat.Xk[2] = NAVI_ATT_FIX_LIM * 2.0;
						//}
						//else if (2 == flg_fhase)
						//{
						//	s_IntStrct_int_navi->NaviKfMat.Xk[3] = NAVI_VEL_FIX_LIM * 2.0;
						//	s_IntStrct_int_navi->NaviKfMat.Xk[4] = NAVI_VEL_FIX_LIM * 2.0;
						//	s_IntStrct_int_navi->NaviKfMat.Xk[5] = NAVI_VEL_FIX_LIM * 2.0;
						//}
						//else if (3 == flg_fhase)
						//{
						//	s_IntStrct_int_navi->NaviKfMat.Xk[6] = NAVI_POS_FIX_LIM * 2.0;
						//	s_IntStrct_int_navi->NaviKfMat.Xk[7] = NAVI_POS_FIX_LIM * 2.0;
						//	s_IntStrct_int_navi->NaviKfMat.Xk[8] = NAVI_POS_FIX_LIM * 2.0;
						//}
						//else if (4 == flg_fhase)
						//{
						//	s_IntStrct_int_navi->NaviKfMat.Pxx[tmp_i * NAVI_KF_DX + tmp_i] = s_IntStrct_int_navi->NaviKfMat.Pxx_max[tmp_i] * 2.0;
						//}
						//else if(5 == flg_fhase)
						//{
						//	s_IntStrct_int_navi->NaviKfMat.Pxx[tmp_i * NAVI_KF_DX + tmp_i] = s_IntStrct_int_navi->NaviKfMat.Pxx_max[tmp_i] * 2.0;
						//}
						//else
						//{
						//}
#endif // Test
						/*状态向量Xk(修正量)的限幅以及超限处理*/
						if (0 == s_IntStrct_int_navi->Xk_judgement_function(s_IntStrct_int_navi->NaviKfMat.Xk))
						{
							s_IntStrct_int_navi->NaviKfMat.Xk_abnormalCnt++;/*Xk超限计数*/
						}
						else
						{
							s_IntStrct_int_navi->NaviKfMat.Xk_abnormalCnt = 0;
						}

						/*方差矩阵Pxx对角线元素的限幅及超限处理
						memset(s_IntStrct_int_navi->NaviKfMat.Pxx_state, 0, sizeof(s_IntStrct_int_navi->NaviKfMat.Pxx_state));
						for (i = 0; i < NAVI_KF_DX; i++)
						{
							Pxx_Constrain(
								i,
								s_IntStrct_int_navi->NaviKfMat.Pxx,
								s_IntStrct_int_navi->NaviKfMat.Pxx_state,
								s_IntStrct_int_navi->NaviKfMat.Pxx_min,
								s_IntStrct_int_navi->NaviKfMat.Pxx_max,
								NAVI_KF_DX
							);
							Pxx_over_max_cnt = Pxx_over_max_cnt + (unsigned char)s_IntStrct_int_navi->NaviKfMat.Pxx_state[i];
						}*/
						if (0 != Pxx_over_max_cnt)
						{
							s_IntStrct_int_navi->NaviKfMat.Pxx_abnormalCnt++;
						}
						else
						{
							s_IntStrct_int_navi->NaviKfMat.Pxx_abnormalCnt = 0;
						}

						/*超限计数判断*/
						if ((3 < s_IntStrct_int_navi->NaviKfMat.Pxx_abnormalCnt) || (10 <= s_IntStrct_int_navi->NaviKfMat.Xk_abnormalCnt))
						{
							s_IntStrct_int_navi->NaviKfMat.Error_Code = SINS_GNSS_DIVERGENT;/*组合导航发散状态标识*/
							s_IntStrct_int_navi->NaviKfMat.Kalman_continuous_Cnt = 0;
							s_IntStrct_int_navi->NaviKfMat.Kalman_total_Cnt--;
							s_IntStrct_int_navi->NaviKfMat.STR_flg = 0;/*重启卡尔曼滤波*/
							return;
						}
						else
						{
#ifdef Test
							//memcpy(s_IntStrct_int_navi->NaviKfMat.Xk, Xk_tsting, sizeof(Xk_tsting));
							//memcpy(s_IntStrct_int_navi->NaviKfMat.Pxx, Pxx_tsting, sizeof(Pxx_tsting));
#endif // Test
							s_IntStrct_int_navi->NaviKfMat.FdBk_flg = 1;
							if (5 < s_IntStrct_int_navi->NaviKfMat.Kalman_continuous_Cnt)
							{
								s_IntStrct_int_navi->NaviKfMat.Error_Code = SINS_GNSS_CONVERGENT;/*组合导航收敛状态标识*/
							}
						}
					}
					else
					{	/*滤波矩阵不可逆*/
						s_IntStrct_int_navi->NaviKfMat.Error_Code = MATRIX_SINGULAR;/*矩阵不可逆状态标识*/
						s_IntStrct_int_navi->NaviKfMat.Kalman_continuous_Cnt = 0;
						s_IntStrct_int_navi->NaviKfMat.Kalman_total_Cnt--;
						s_IntStrct_int_navi->NaviKfMat.STR_flg = 0;/*重启卡尔曼滤波*/
						return;
					}
				}
			}
			else
			{
				if (s_Nain_int_navi->Gnss.LCT_flg)
				{
					s_Nain_int_navi->Gnss.LCT_flg = 0;
					s_IntStrct_int_navi->NaviKfMat.LCT_Cnt++;
					s_IntStrct_int_navi->NaviKfMat.LCT_Flg_Cycle_Count = 0;
				}
				s_IntStrct_int_navi->NaviKfMat.GPSData_abnormalCnt++;
				s_IntStrct_int_navi->NaviKfMat.Kalman_continuous_Cnt = 0;
				if (1 <= s_IntStrct_int_navi->NaviKfMat.GPSData_abnormalCnt)
				{
					if (NAVI_GNSS_LONG_TERM_CNT <= s_IntStrct_int_navi->NaviKfMat.GPSData_abnormalCnt)
					{
						if (200 < s_IntStrct_int_navi->NaviKfMat.GPSData_abnormalCnt)
						{
							/*防止计数器溢出*/
							s_IntStrct_int_navi->NaviKfMat.GPSData_abnormalCnt = 66;
						}
						if (!s_IntStrct_int_navi->NaviKfMat.clock_abnormal)
						{
							s_IntStrct_int_navi->NaviKfMat.Error_Code = GPS_LONG_TERM_LOSS;/*卫星导航数据长时无效，无效次数大于10次*/
						}
						else
						{
							s_IntStrct_int_navi->NaviKfMat.clock_abnormal = 0;
						}
					}
					else
					{
						if (!s_IntStrct_int_navi->NaviKfMat.clock_abnormal)
						{
							s_IntStrct_int_navi->NaviKfMat.Error_Code = GPS_SHORT_TERM_LOSS;/*卫星导航数据短时无效，无效次数小于10次*/
						}
						else
						{
							s_IntStrct_int_navi->NaviKfMat.clock_abnormal = 0;
						}
					}
				}
			}
#ifdef Test
			memcpy(NaviKf_Xk, s_IntStrct_int_navi->NaviKfMat.Xk, NAVI_KF_DX * sizeof(double));
			NaviKf_PxxDiag[0] = s_IntStrct_int_navi->NaviKfMat.Pxx[0];
			NaviKf_PxxDiag[1] = s_IntStrct_int_navi->NaviKfMat.Pxx[16];
			NaviKf_PxxDiag[2] = s_IntStrct_int_navi->NaviKfMat.Pxx[32];
			NaviKf_PxxDiag[3] = s_IntStrct_int_navi->NaviKfMat.Pxx[48];
			NaviKf_PxxDiag[4] = s_IntStrct_int_navi->NaviKfMat.Pxx[64];
			NaviKf_PxxDiag[5] = s_IntStrct_int_navi->NaviKfMat.Pxx[80];
			NaviKf_PxxDiag[6] = s_IntStrct_int_navi->NaviKfMat.Pxx[96];
			NaviKf_PxxDiag[7] = s_IntStrct_int_navi->NaviKfMat.Pxx[112];
			NaviKf_PxxDiag[8] = s_IntStrct_int_navi->NaviKfMat.Pxx[128];
			NaviKf_PxxDiag[9] = s_IntStrct_int_navi->NaviKfMat.Pxx[144];
			NaviKf_PxxDiag[10] = s_IntStrct_int_navi->NaviKfMat.Pxx[160];
			NaviKf_PxxDiag[11] = s_IntStrct_int_navi->NaviKfMat.Pxx[176];
			NaviKf_PxxDiag[12] = s_IntStrct_int_navi->NaviKfMat.Pxx[192];
			NaviKf_PxxDiag[13] = s_IntStrct_int_navi->NaviKfMat.Pxx[208];
			NaviKf_PxxDiag[14] = s_IntStrct_int_navi->NaviKfMat.Pxx[224];
#endif // Test
		}
	}
}

void gps_data_process_ENU(double* pos_blh, double* vel_enu, double* gps_now)
{
	memcpy(gps_now, vel_enu, 3 * sizeof(double));
	memcpy(&gps_now[3], pos_blh, 3 * sizeof(double));
}

void gps_data_process_ECEF(double* pos_ecef, double* vel_ecef, double* gps_now)
{
	EToENU_avp(pos_ecef, vel_ecef, &gps_now[3], gps_now);
}

void gps_data_process_PXYZ_VENU(double* pos_ecef, double* vel_enu, double* gps_now)
{
	double vel_ecef_tmp[3] = { 0.0,0.0,0.0 };
	EToENU_avp(pos_ecef, vel_ecef_tmp, &gps_now[3], gps_now);
	gps_now[0] = vel_enu[0];
	gps_now[1] = vel_enu[1];
	gps_now[2] = vel_enu[2];
}

void gps_data_process_BLH_VXYZ(double* pos_blh, double* vel_ecef, double* gps_now)
{
	double vel_enu_tmp[3] = { 0.0,0.0,0.0 };
	double gps_ecef_tmp[6] = { 0.0,0.0,0.0,0.0,0.0,0.0 };
	double Cen_tmp[9] = { 0.0 }, Cne_tmp[9] = { 0.0 };
	ENUToE_avp(pos_blh, vel_enu_tmp, &gps_ecef_tmp[3], gps_ecef_tmp, Cen_tmp, Cne_tmp);
	Matrix_Mul(3, 3, 1, Cne_tmp, vel_ecef, gps_now);
	gps_now[3] = pos_blh[0];
	gps_now[4] = pos_blh[1];
	gps_now[5] = pos_blh[2];
}

void trigger_internel(INTERNAL* s_IntStrct_trigger, NAVI_INPUT* s_Nain_trigger)
{
	/*首次定位后开启周期性触发脉冲标志及数据标志功能*/
	if (s_Nain_trigger->Gnss.LCT_flg)
	{
		s_Nain_trigger->Gnss.Pulse_flg = 1;
		s_Nain_trigger->Gnss.Data_flg = 1;
	}
	else
	{
		s_Nain_trigger->Gnss.Pulse_flg = 0;
		s_Nain_trigger->Gnss.Data_flg = 0;
	}
	/*定位标志周期异常判断*/
	if (s_IntStrct_trigger->NaviKfMat.LCT_Cnt > 0)
	{
		if (s_IntStrct_trigger->NaviKfMat.LCT_Flg_Cycle_Count > (unsigned int)((double)s_IntStrct_trigger->NaviKfMat.mucnt * 1.5))
		{
			s_IntStrct_trigger->NaviKfMat.clock_abnormal = 1;
			s_IntStrct_trigger->NaviKfMat.Error_Code = LCT_CYCLE_UNDER_FRE;
		}
		if ((s_Nain_trigger->Gnss.LCT_flg == 1) && (s_IntStrct_trigger->NaviKfMat.LCT_Flg_Cycle_Count < (unsigned int)((double)s_IntStrct_trigger->NaviKfMat.mucnt * 0.5)))
		{
			s_IntStrct_trigger->NaviKfMat.clock_abnormal = 1;
			s_IntStrct_trigger->NaviKfMat.Error_Code = LCT_CYCLE_OVER_FRE;
		}
	}
}

void trigger_externel(INTERNAL* s_IntStrct_trigger, NAVI_INPUT* s_Nain_trigger)
{
	/*脉冲周期异常判断*/
	if (s_IntStrct_trigger->NaviKfMat.Pulse_Cnt > 0)
	{
		if (s_IntStrct_trigger->NaviKfMat.Pulse_Cycle_Count > (unsigned int)((double)s_IntStrct_trigger->NaviKfMat.mucnt * 1.5))
		{
			s_IntStrct_trigger->NaviKfMat.clock_abnormal = 1;
			s_IntStrct_trigger->NaviKfMat.Error_Code = PULSE_CYCLE_UNDER_FRE;
		}
		if ((s_Nain_trigger->Gnss.Pulse_flg == 1) && (s_IntStrct_trigger->NaviKfMat.Pulse_Cycle_Count < (unsigned int)((double)s_IntStrct_trigger->NaviKfMat.mucnt * 0.5)))
		{
			s_IntStrct_trigger->NaviKfMat.clock_abnormal = 1;
			s_IntStrct_trigger->NaviKfMat.Error_Code = PULSE_CYCLE_OVER_FRE;
		}
	}
	/*数据周期异常判断*/
	if (s_IntStrct_trigger->NaviKfMat.Data_Cnt > 0)
	{
		if (s_IntStrct_trigger->NaviKfMat.Data_Cycle_Count > (unsigned int)((double)s_IntStrct_trigger->NaviKfMat.mucnt * 1.5))
		{
			s_IntStrct_trigger->NaviKfMat.clock_abnormal = 1;
			if (PULSE_CYCLE_UNDER_FRE == s_IntStrct_trigger->NaviKfMat.Error_Code)
			{
				s_IntStrct_trigger->NaviKfMat.Error_Code = PULSE_DATA_CYCLE_UNDER_FRE;
			}
			else
			{
				s_IntStrct_trigger->NaviKfMat.Error_Code = DATA_CYCLE_UNDER_FRE;
			}
		}
		if ((s_Nain_trigger->Gnss.Data_flg == 1) && (s_IntStrct_trigger->NaviKfMat.Data_Cycle_Count < (unsigned int)((double)s_IntStrct_trigger->NaviKfMat.mucnt * 0.5)))
		{
			s_IntStrct_trigger->NaviKfMat.clock_abnormal = 1;
			if (PULSE_CYCLE_OVER_FRE == s_IntStrct_trigger->NaviKfMat.Error_Code)
			{
				s_IntStrct_trigger->NaviKfMat.Error_Code = PULSE_DATA_CYCLE_OVER_FRE;
			}
			else
			{
				s_IntStrct_trigger->NaviKfMat.Error_Code = DATA_CYCLE_OVER_FRE;
			}
		}
	}
}

void integral_navigation_fix_VP(INTERNAL* s_IntStrct_fix)
{
	unsigned char i = 0;
	/*feedback to SINS at first time, cover*/
	if (s_IntStrct_fix->NaviKfMat.Cover_flg)
	{
		s_IntStrct_fix->NaviKfMat.cover_steps_cnt++;
		if (s_IntStrct_fix->NaviKfMat.cover_steps_cnt >= NAVI_COVER_STEPS)
		{
			s_IntStrct_fix->NaviKfMat.cover_steps_cnt = 0;
			s_IntStrct_fix->NaviKfMat.Cover_flg = 0;
			memset(s_IntStrct_fix->NaviKfMat.Delt_Cover, 0, sizeof(s_IntStrct_fix->NaviKfMat.Delt_Cover));
		}
		s_IntStrct_fix->SINSdata.Venu[0] += s_IntStrct_fix->NaviKfMat.Delt_Cover[0];
		s_IntStrct_fix->SINSdata.Venu[1] += s_IntStrct_fix->NaviKfMat.Delt_Cover[1];
		s_IntStrct_fix->SINSdata.Venu[2] += s_IntStrct_fix->NaviKfMat.Delt_Cover[2];
		s_IntStrct_fix->SINSdata.Lat += s_IntStrct_fix->NaviKfMat.Delt_Cover[3];
		s_IntStrct_fix->SINSdata.Lon += s_IntStrct_fix->NaviKfMat.Delt_Cover[4];
		s_IntStrct_fix->SINSdata.Alt += s_IntStrct_fix->NaviKfMat.Delt_Cover[5];
	}

	/*kalman filtering estimation feedback to SINS, Velocity and Position*/
	if (s_IntStrct_fix->NaviKfMat.FdBk_flg)
	{
		s_IntStrct_fix->NaviKfMat.FdBk_flg = 0;
		s_IntStrct_fix->SINSdata.Venu[0] -= s_IntStrct_fix->NaviKfMat.Xk[3] * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Venu[1] -= s_IntStrct_fix->NaviKfMat.Xk[4] * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Venu[2] -= s_IntStrct_fix->NaviKfMat.Xk[5] * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Lat -= s_IntStrct_fix->NaviKfMat.Xk[6] / NAVI_SCALE_LATLON * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Lon -= s_IntStrct_fix->NaviKfMat.Xk[7] / NAVI_SCALE_LATLON * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Alt -= s_IntStrct_fix->NaviKfMat.Xk[8] * SINS_COEF_FB;
		for (i = 0; i < 6; i++)
		{
			s_IntStrct_fix->NaviKfMat.Xk[3 + i] = (1.0 - SINS_COEF_FB) * s_IntStrct_fix->NaviKfMat.Xk[3 + i];
		}
		s_IntStrct_fix->NaviKfMat.kalman_gapping_time = 0.0;
		memcpy(s_IntStrct_fix->NaviKfMat.Xk_latest, s_IntStrct_fix->NaviKfMat.Xk, sizeof(s_IntStrct_fix->NaviKfMat.Xk_latest));
		memcpy(s_IntStrct_fix->NaviKfMat.Pxx_latest, s_IntStrct_fix->NaviKfMat.Pxx, sizeof(s_IntStrct_fix->NaviKfMat.Pxx_latest));
	}
}

void integral_navigation_fix_AVP(INTERNAL* s_IntStrct_fix)
{
	unsigned char i = 0;
	double tmp_phi[3] = { 0.0,0.0,0.0 };
	/*feedback to SINS at first time, cover*/
	if (s_IntStrct_fix->NaviKfMat.Cover_flg)
	{
		s_IntStrct_fix->NaviKfMat.cover_steps_cnt++;
		if (s_IntStrct_fix->NaviKfMat.cover_steps_cnt >= NAVI_COVER_STEPS)
		{
			s_IntStrct_fix->NaviKfMat.cover_steps_cnt = 0;
			s_IntStrct_fix->NaviKfMat.Cover_flg = 0;
			memset(s_IntStrct_fix->NaviKfMat.Delt_Cover, 0, sizeof(s_IntStrct_fix->NaviKfMat.Delt_Cover));
		}
		s_IntStrct_fix->SINSdata.Venu[0] += s_IntStrct_fix->NaviKfMat.Delt_Cover[0];
		s_IntStrct_fix->SINSdata.Venu[1] += s_IntStrct_fix->NaviKfMat.Delt_Cover[1];
		s_IntStrct_fix->SINSdata.Venu[2] += s_IntStrct_fix->NaviKfMat.Delt_Cover[2];
		s_IntStrct_fix->SINSdata.Lat += s_IntStrct_fix->NaviKfMat.Delt_Cover[3];
		s_IntStrct_fix->SINSdata.Lon += s_IntStrct_fix->NaviKfMat.Delt_Cover[4];
		s_IntStrct_fix->SINSdata.Alt += s_IntStrct_fix->NaviKfMat.Delt_Cover[5];
	}

	/*kalman filtering estimation feedback to SINS, Attitude, Velocity and Position*/
	if (s_IntStrct_fix->NaviKfMat.FdBk_flg)
	{
		s_IntStrct_fix->NaviKfMat.FdBk_flg = 0;

		if (s_IntStrct_fix->SINSdata.Vel > 1.0)
		{
			tmp_phi[0] = s_IntStrct_fix->NaviKfMat.Xk[0] * SINS_COEF_FB;
			tmp_phi[1] = s_IntStrct_fix->NaviKfMat.Xk[1] * SINS_COEF_FB;
			tmp_phi[2] = s_IntStrct_fix->NaviKfMat.Xk[2] * SINS_COEF_FB;
			qdelphi(s_IntStrct_fix->SINSdata.Qnb, tmp_phi);
			Diffusion_Qnb(s_IntStrct_fix->SINSdata.Qnb, s_IntStrct_fix->SINSdata.Cnb, s_IntStrct_fix->SINSdata.Cbn, s_IntStrct_fix->SINSdata.Att);
			for (i = 0; i < 3; i++)
			{
				s_IntStrct_fix->NaviKfMat.Xk[i] = (1.0 - SINS_COEF_FB) * s_IntStrct_fix->NaviKfMat.Xk[i];
			}
		}
		else
		{
			s_IntStrct_fix->NaviKfMat.Xk[0] = 0.0;
			s_IntStrct_fix->NaviKfMat.Xk[1] = 0.0;
			s_IntStrct_fix->NaviKfMat.Xk[2] = 0.0;
		}
		s_IntStrct_fix->SINSdata.Venu[0] -= s_IntStrct_fix->NaviKfMat.Xk[3] * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Venu[1] -= s_IntStrct_fix->NaviKfMat.Xk[4] * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Venu[2] -= s_IntStrct_fix->NaviKfMat.Xk[5] * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Lat -= s_IntStrct_fix->NaviKfMat.Xk[6] / NAVI_SCALE_LATLON * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Lon -= s_IntStrct_fix->NaviKfMat.Xk[7] / NAVI_SCALE_LATLON * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Alt -= s_IntStrct_fix->NaviKfMat.Xk[8] * SINS_COEF_FB;
		for (i = 3; i < 9; i++)
		{
			s_IntStrct_fix->NaviKfMat.Xk[i] = (1.0 - SINS_COEF_FB) * s_IntStrct_fix->NaviKfMat.Xk[i];
		}
		/*成功修正之后，保存当前的状态及方差，供时间更新热启动时使用*/
		s_IntStrct_fix->NaviKfMat.kalman_gapping_time = 0.0;
		memcpy(s_IntStrct_fix->NaviKfMat.Xk_latest, s_IntStrct_fix->NaviKfMat.Xk, sizeof(s_IntStrct_fix->NaviKfMat.Xk_latest));
		memcpy(s_IntStrct_fix->NaviKfMat.Pxx_latest, s_IntStrct_fix->NaviKfMat.Pxx, sizeof(s_IntStrct_fix->NaviKfMat.Pxx_latest));
	}
}

void integral_navigation_fix_AVPED(INTERNAL* s_IntStrct_fix)
{
	unsigned char i = 0;
	double tmp_phi[3] = { 0.0,0.0,0.0 };
	/*feedback to SINS at first time, cover*/
	if (s_IntStrct_fix->NaviKfMat.Cover_flg)
	{
		s_IntStrct_fix->NaviKfMat.cover_steps_cnt++;
		if (s_IntStrct_fix->NaviKfMat.cover_steps_cnt >= NAVI_COVER_STEPS)
		{
			s_IntStrct_fix->NaviKfMat.cover_steps_cnt = 0;
			s_IntStrct_fix->NaviKfMat.Cover_flg = 0;
			memset(s_IntStrct_fix->NaviKfMat.Delt_Cover, 0, sizeof(s_IntStrct_fix->NaviKfMat.Delt_Cover));
		}
		s_IntStrct_fix->SINSdata.Venu[0] += s_IntStrct_fix->NaviKfMat.Delt_Cover[0];
		s_IntStrct_fix->SINSdata.Venu[1] += s_IntStrct_fix->NaviKfMat.Delt_Cover[1];
		s_IntStrct_fix->SINSdata.Venu[2] += s_IntStrct_fix->NaviKfMat.Delt_Cover[2];
		s_IntStrct_fix->SINSdata.Lat += s_IntStrct_fix->NaviKfMat.Delt_Cover[3];
		s_IntStrct_fix->SINSdata.Lon += s_IntStrct_fix->NaviKfMat.Delt_Cover[4];
		s_IntStrct_fix->SINSdata.Alt += s_IntStrct_fix->NaviKfMat.Delt_Cover[5];
	}
	/*kalman filtering estimation feedback to SINS, Attitude, Velocity, Position and drift bias*/
	if (s_IntStrct_fix->NaviKfMat.FdBk_flg)
	{
		s_IntStrct_fix->NaviKfMat.FdBk_flg = 0;
		if (s_IntStrct_fix->SINSdata.Vel > 1.0)
		{
			tmp_phi[0] = s_IntStrct_fix->NaviKfMat.Xk[0] * SINS_COEF_FB;
			tmp_phi[1] = s_IntStrct_fix->NaviKfMat.Xk[1] * SINS_COEF_FB;
			tmp_phi[2] = s_IntStrct_fix->NaviKfMat.Xk[2] * SINS_COEF_FB;
			qdelphi(s_IntStrct_fix->SINSdata.Qnb, tmp_phi);
			Diffusion_Qnb(s_IntStrct_fix->SINSdata.Qnb, s_IntStrct_fix->SINSdata.Cnb, s_IntStrct_fix->SINSdata.Cbn, s_IntStrct_fix->SINSdata.Att);
			for (i = 0; i < 3; i++)
			{
				s_IntStrct_fix->NaviKfMat.Xk[i] = (1.0 - SINS_COEF_FB) * s_IntStrct_fix->NaviKfMat.Xk[i];
			}
		}
		else
		{
			s_IntStrct_fix->NaviKfMat.Xk[0] = 0.0;
			s_IntStrct_fix->NaviKfMat.Xk[1] = 0.0;
			s_IntStrct_fix->NaviKfMat.Xk[2] = 0.0;
		}
		s_IntStrct_fix->SINSdata.Venu[0] -= s_IntStrct_fix->NaviKfMat.Xk[3] * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Venu[1] -= s_IntStrct_fix->NaviKfMat.Xk[4] * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Venu[2] -= s_IntStrct_fix->NaviKfMat.Xk[5] * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Lat -= s_IntStrct_fix->NaviKfMat.Xk[6] / NAVI_SCALE_LATLON * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Lon -= s_IntStrct_fix->NaviKfMat.Xk[7] / NAVI_SCALE_LATLON * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Alt -= s_IntStrct_fix->NaviKfMat.Xk[8] * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Inseb[0] += s_IntStrct_fix->NaviKfMat.Xk[9] * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Inseb[1] += s_IntStrct_fix->NaviKfMat.Xk[10] * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Inseb[2] += s_IntStrct_fix->NaviKfMat.Xk[11] * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Insdb[0] += s_IntStrct_fix->NaviKfMat.Xk[12] * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Insdb[1] += s_IntStrct_fix->NaviKfMat.Xk[13] * SINS_COEF_FB;
		s_IntStrct_fix->SINSdata.Insdb[2] += s_IntStrct_fix->NaviKfMat.Xk[14] * SINS_COEF_FB;
		for (i = 3; i < NAVI_KF_DX; i++)
		{
			s_IntStrct_fix->NaviKfMat.Xk[i] = (1.0 - SINS_COEF_FB) * s_IntStrct_fix->NaviKfMat.Xk[i];
		}
		/*成功修正之后，保存当前的状态及方差，供时间更新热启动时使用*/
		s_IntStrct_fix->NaviKfMat.kalman_gapping_time = 0.0;
		memcpy(s_IntStrct_fix->NaviKfMat.Xk_latest, s_IntStrct_fix->NaviKfMat.Xk, sizeof(s_IntStrct_fix->NaviKfMat.Xk_latest));
		memcpy(s_IntStrct_fix->NaviKfMat.Pxx_latest, s_IntStrct_fix->NaviKfMat.Pxx, sizeof(s_IntStrct_fix->NaviKfMat.Pxx_latest));
	}
}

void integral_navigation_fix_Adaptive(INTERNAL* s_IntStrct_fix)
{
	unsigned char i = 0;
	double norm_acc = norm3(s_IntStrct_fix->SINSdata.AccXYZ);

	/*feedback to SINS at first time, cover*/
	if (s_IntStrct_fix->NaviKfMat.Cover_flg)
	{
		s_IntStrct_fix->NaviKfMat.cover_steps_cnt++;
		if (s_IntStrct_fix->NaviKfMat.cover_steps_cnt >= NAVI_COVER_STEPS)
		{
			s_IntStrct_fix->NaviKfMat.cover_steps_cnt = 0;
			s_IntStrct_fix->NaviKfMat.Cover_flg = 0;
			memset(s_IntStrct_fix->NaviKfMat.Delt_Cover, 0, sizeof(s_IntStrct_fix->NaviKfMat.Delt_Cover));
		}
		s_IntStrct_fix->SINSdata.Venu[0] += s_IntStrct_fix->NaviKfMat.Delt_Cover[0];
		s_IntStrct_fix->SINSdata.Venu[1] += s_IntStrct_fix->NaviKfMat.Delt_Cover[1];
		s_IntStrct_fix->SINSdata.Venu[2] += s_IntStrct_fix->NaviKfMat.Delt_Cover[2];
		s_IntStrct_fix->SINSdata.Lat += s_IntStrct_fix->NaviKfMat.Delt_Cover[3];
		s_IntStrct_fix->SINSdata.Lon += s_IntStrct_fix->NaviKfMat.Delt_Cover[4];
		s_IntStrct_fix->SINSdata.Alt += s_IntStrct_fix->NaviKfMat.Delt_Cover[5];
	}

	if (norm_acc > NAVI_Att_EB_DB_Fix_Acc_MIN)
	{
		/*kalman filtering estimation feedback to SINS, Attitude, Velocity, Position and drift bias*/
		if (s_IntStrct_fix->NaviKfMat.FdBk_flg)
		{
			s_IntStrct_fix->NaviKfMat.FdBk_flg = 0;
			qdelphi(s_IntStrct_fix->SINSdata.Qnb, s_IntStrct_fix->NaviKfMat.Xk);
			Diffusion_Qnb(s_IntStrct_fix->SINSdata.Qnb, s_IntStrct_fix->SINSdata.Cnb, s_IntStrct_fix->SINSdata.Cbn, s_IntStrct_fix->SINSdata.Att);
			s_IntStrct_fix->SINSdata.Venu[0] -= s_IntStrct_fix->NaviKfMat.Xk[3] * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Venu[1] -= s_IntStrct_fix->NaviKfMat.Xk[4] * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Venu[2] -= s_IntStrct_fix->NaviKfMat.Xk[5] * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Lat -= s_IntStrct_fix->NaviKfMat.Xk[6] / NAVI_SCALE_LATLON * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Lon -= s_IntStrct_fix->NaviKfMat.Xk[7] / NAVI_SCALE_LATLON * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Alt -= s_IntStrct_fix->NaviKfMat.Xk[8] * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Inseb[0] += s_IntStrct_fix->NaviKfMat.Xk[9] * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Inseb[1] += s_IntStrct_fix->NaviKfMat.Xk[10] * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Inseb[2] += s_IntStrct_fix->NaviKfMat.Xk[11] * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Insdb[0] += s_IntStrct_fix->NaviKfMat.Xk[12] * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Insdb[1] += s_IntStrct_fix->NaviKfMat.Xk[13] * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Insdb[2] += s_IntStrct_fix->NaviKfMat.Xk[14] * SINS_COEF_FB;
			for (i = 0; i < NAVI_KF_DX; i++)
			{
				s_IntStrct_fix->NaviKfMat.Xk[i] = (1.0 - SINS_COEF_FB) * s_IntStrct_fix->NaviKfMat.Xk[i];
			}
		}
	}
	else if (norm_acc > NAVI_Att_Fix_Acc_MIN)
	{
		/*kalman filtering estimation feedback to SINS, Attitude, Velocity and Position*/
		if (s_IntStrct_fix->NaviKfMat.FdBk_flg)
		{
			s_IntStrct_fix->NaviKfMat.FdBk_flg = 0;
			qdelphi(s_IntStrct_fix->SINSdata.Qnb, s_IntStrct_fix->NaviKfMat.Xk);
			Diffusion_Qnb(s_IntStrct_fix->SINSdata.Qnb, s_IntStrct_fix->SINSdata.Cnb, s_IntStrct_fix->SINSdata.Cbn, s_IntStrct_fix->SINSdata.Att);
			s_IntStrct_fix->SINSdata.Venu[0] -= s_IntStrct_fix->NaviKfMat.Xk[3] * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Venu[1] -= s_IntStrct_fix->NaviKfMat.Xk[4] * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Venu[2] -= s_IntStrct_fix->NaviKfMat.Xk[5] * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Lat -= s_IntStrct_fix->NaviKfMat.Xk[6] / NAVI_SCALE_LATLON * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Lon -= s_IntStrct_fix->NaviKfMat.Xk[7] / NAVI_SCALE_LATLON * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Alt -= s_IntStrct_fix->NaviKfMat.Xk[8] * SINS_COEF_FB;
			for (i = 0; i < 9; i++)
			{
				s_IntStrct_fix->NaviKfMat.Xk[i] = (1.0 - SINS_COEF_FB) * s_IntStrct_fix->NaviKfMat.Xk[i];
			}
		}
	}
	else
	{
		/*kalman filtering estimation feedback to SINS, Velocity and Position*/
		if (s_IntStrct_fix->NaviKfMat.FdBk_flg)
		{
			s_IntStrct_fix->NaviKfMat.FdBk_flg = 0;
			s_IntStrct_fix->SINSdata.Venu[0] -= s_IntStrct_fix->NaviKfMat.Xk[3] * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Venu[1] -= s_IntStrct_fix->NaviKfMat.Xk[4] * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Venu[2] -= s_IntStrct_fix->NaviKfMat.Xk[5] * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Lat -= s_IntStrct_fix->NaviKfMat.Xk[6] / NAVI_SCALE_LATLON * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Lon -= s_IntStrct_fix->NaviKfMat.Xk[7] / NAVI_SCALE_LATLON * SINS_COEF_FB;
			s_IntStrct_fix->SINSdata.Alt -= s_IntStrct_fix->NaviKfMat.Xk[8] * SINS_COEF_FB;
			for (i = 0; i < 6; i++)
			{
				s_IntStrct_fix->NaviKfMat.Xk[3 + i] = (1.0 - SINS_COEF_FB) * s_IntStrct_fix->NaviKfMat.Xk[3 + i];
			}
		}
	}
}

bool_t Leverness(INTERNAL* internal_level, NAVI_INPUT* s_Nain_CA)
{
	unsigned char i;
	if (internal_level->SINSdata.Num < (unsigned int)(internal_level->SINSdata.DurNum_CA + 1))
	{
		internal_level->SINSdata.mean_acc_CA[0] += internal_level->SINSdata.AccXYZ[0];
		internal_level->SINSdata.mean_acc_CA[1] += internal_level->SINSdata.AccXYZ[1];
		internal_level->SINSdata.mean_acc_CA[2] += internal_level->SINSdata.AccXYZ[2];
		if (internal_level->SINSdata.Num >= internal_level->SINSdata.DurNum_CA)
		{
			for (i = 0; i < 3; i++)
			{
				internal_level->SINSdata.mean_acc_CA[i] = internal_level->SINSdata.mean_acc_CA[i] / internal_level->SINSdata.Num;
			}
			internal_level->SINSdata.Att[0] = Safe_asin(internal_level->SINSdata.mean_acc_CA[1] / NAVI_G0);
			internal_level->SINSdata.Att[1] = -Safe_atan2(internal_level->SINSdata.mean_acc_CA[0], internal_level->SINSdata.mean_acc_CA[2]);
			internal_level->SINSdata.Att[2] = s_Nain_CA->Avp0[2];

			//初始姿态成功获取
			Diffusion_Att(
				internal_level->SINSdata.Att,
				internal_level->SINSdata.Cnb,
				internal_level->SINSdata.Cbn,
				internal_level->SINSdata.Qnb
			);

			memcpy(internal_level->SINSdata.Att_CA, internal_level->SINSdata.Att, sizeof(internal_level->SINSdata.Att_CA));
			memcpy(internal_level->SINSdata.Qnb_CA, internal_level->SINSdata.Qnb, sizeof(internal_level->SINSdata.Qnb_CA));
			memcpy(internal_level->SINSdata.Cnb_CA, internal_level->SINSdata.Cnb, sizeof(internal_level->SINSdata.Cnb_CA));
			memcpy(internal_level->SINSdata.Cbn_CA, internal_level->SINSdata.Cbn, sizeof(internal_level->SINSdata.Cbn_CA));
			return 1;
		}
	}
	return 0;
}

/*function: get*/
bool_t Coarse_Align(INTERNAL* s_IntStrct_CA, NAVI_INPUT* s_Nain_CA)
{
	unsigned char i = 0;
	double sl = 0.0, cl = 0.0;
	double Pos_in_mid[3] = { 0.0,0.0,0.0 }, Pos_in_end[3] = { 0.0,0.0,0.0 };
	double dvibm[3] = { 0.0,0.0,0.0 }, fib[3] = { 0.0,0.0,0.0 };
	double swiet = 0.0, cwiet = 0.0;
	double cnin[9] = { 0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0 };
	double qnin[4] = { 1.0,0.0,0.0,0.0 }, qinib[4] = { 1.0,0.0,0.0,0.0 }, qnib[4] = { 1.0,0.0,0.0,0.0 };

	/*sum of IMUdata*/
	for (i = 0; i < 3; i++)
	{
		s_IntStrct_CA->SINSdata.mean_phim_CA[i] += s_IntStrct_CA->SINSdata.phim[i];
		s_IntStrct_CA->SINSdata.mean_omg2_CA[i] += s_IntStrct_CA->SINSdata.phim[i] * s_IntStrct_CA->SINSdata.Freq_IMU * s_IntStrct_CA->SINSdata.phim[i] * s_IntStrct_CA->SINSdata.Freq_IMU;
		s_IntStrct_CA->SINSdata.mean_dvbm_CA[i] += s_IntStrct_CA->SINSdata.dvbm[i];
		s_IntStrct_CA->SINSdata.mean_acc2_CA[i] += s_IntStrct_CA->SINSdata.dvbm[i] * s_IntStrct_CA->SINSdata.Freq_IMU * s_IntStrct_CA->SINSdata.dvbm[i] * s_IntStrct_CA->SINSdata.Freq_IMU;
	}
	/*trans sf(specific force) from body-sys to inertial-body-sys*/
	qmulv(s_IntStrct_CA->SINSdata.qibb_CA, s_IntStrct_CA->SINSdata.dvbm, dvibm);
	for (i = 0; i < 3; i++)
	{
		/*integration of sf in inertial-body-sys, vel-ib*/
		fib[i] = dvibm[i] * s_IntStrct_CA->SINSdata.Freq_IMU;
		s_IntStrct_CA->SINSdata.Vib_CA[i] += fib[i] * s_IntStrct_CA->SINSdata.nts;

		/*integration of velocity (pos) in inertial-body-sys, pos-ib*/
		s_IntStrct_CA->SINSdata.Pos_ib_end_CA[i] += s_IntStrct_CA->SINSdata.Vib_CA[i] * s_IntStrct_CA->SINSdata.nts;
	}

	/*update quarters(b-to-ib) according to output(wib in b) of gyro*/
	qupdt(s_IntStrct_CA->SINSdata.qibb_CA, s_IntStrct_CA->SINSdata.phim);

	/*recording pos-ib at middle time*/
	if ((s_IntStrct_CA->SINSdata.Num >= s_IntStrct_CA->SINSdata.DurNum_CA / 2) && (0 == s_IntStrct_CA->SINSdata.CA_Half_flg))
	{
		/*标志位，表示已经记录过中间位置了*/
		s_IntStrct_CA->SINSdata.CA_Half_flg = 1;
		s_IntStrct_CA->SINSdata.CA_Half_Num = s_IntStrct_CA->SINSdata.Num;
		for (i = 0; i < 3; i++)
		{
			s_IntStrct_CA->SINSdata.Pos_ib_mid_CA[i] = s_IntStrct_CA->SINSdata.Pos_ib_end_CA[i];
		}
	}

	/*recording pos-ib at ending time*/
	if ((s_IntStrct_CA->SINSdata.Num >= s_IntStrct_CA->SINSdata.DurNum_CA) && (1 == s_IntStrct_CA->SINSdata.CA_Half_flg))
	{
		/*Get latitude by getting the angle between wie vector and gravity vector conducting in b-sys*/
		for (i = 0; i < 3; i++)
		{
			s_IntStrct_CA->SINSdata.mean_phim_CA[i] /= s_IntStrct_CA->SINSdata.Num;
			s_IntStrct_CA->SINSdata.mean_omg2_CA[i] /= s_IntStrct_CA->SINSdata.Num;
			s_IntStrct_CA->SINSdata.mean_dvbm_CA[i] /= s_IntStrct_CA->SINSdata.Num;
			s_IntStrct_CA->SINSdata.mean_acc2_CA[i] /= s_IntStrct_CA->SINSdata.Num;
			s_IntStrct_CA->SINSdata.mean_omg_CA[i] = s_IntStrct_CA->SINSdata.mean_phim_CA[i] * s_IntStrct_CA->SINSdata.Freq_IMU;
			s_IntStrct_CA->SINSdata.mean_acc_CA[i] = s_IntStrct_CA->SINSdata.mean_dvbm_CA[i] * s_IntStrct_CA->SINSdata.Freq_IMU;
			s_IntStrct_CA->SINSdata.sigma_omg_CA[i] = Safe_sqrt(s_IntStrct_CA->SINSdata.mean_omg2_CA[i] - s_IntStrct_CA->SINSdata.mean_omg_CA[i] * s_IntStrct_CA->SINSdata.mean_omg_CA[i]);
			s_IntStrct_CA->SINSdata.sigma_acc_CA[i] = Safe_sqrt(s_IntStrct_CA->SINSdata.mean_acc2_CA[i] - s_IntStrct_CA->SINSdata.mean_acc_CA[i] * s_IntStrct_CA->SINSdata.mean_acc_CA[i]);
		}
#ifdef lat_is_available_in_alignment
		s_IntStrct_CA->SINSdata.Lat = s_Nain_CA->Avp0[6];
		s_IntStrct_CA->SINSdata.Lon = s_Nain_CA->Avp0[7];
		s_IntStrct_CA->SINSdata.Alt = s_Nain_CA->Avp0[8];
#else
		s_IntStrct_CA->SINSdata.Lat = Safe_asin((s_IntStrct_CA->SINSdata.mean_phim_CA[0] * s_IntStrct_CA->SINSdata.mean_dvbm_CA[0] + s_IntStrct_CA->SINSdata.mean_phim_CA[1] * s_IntStrct_CA->SINSdata.mean_dvbm_CA[1] + s_IntStrct_CA->SINSdata.mean_phim_CA[2] * s_IntStrct_CA->SINSdata.mean_dvbm_CA[2])
			/ Safe_sqrt(s_IntStrct_CA->SINSdata.mean_phim_CA[0] * s_IntStrct_CA->SINSdata.mean_phim_CA[0] + s_IntStrct_CA->SINSdata.mean_phim_CA[1] * s_IntStrct_CA->SINSdata.mean_phim_CA[1] + s_IntStrct_CA->SINSdata.mean_phim_CA[2] * s_IntStrct_CA->SINSdata.mean_phim_CA[2])
			/ Safe_sqrt(s_IntStrct_CA->SINSdata.mean_dvbm_CA[0] * s_IntStrct_CA->SINSdata.mean_dvbm_CA[0] + s_IntStrct_CA->SINSdata.mean_dvbm_CA[1] * s_IntStrct_CA->SINSdata.mean_dvbm_CA[1] + s_IntStrct_CA->SINSdata.mean_dvbm_CA[2] * s_IntStrct_CA->SINSdata.mean_dvbm_CA[2]));
#endif
		sl = sin(s_IntStrct_CA->SINSdata.Lat);
		cl = cos(s_IntStrct_CA->SINSdata.Lat);

		/*get pos-in at middle time*/
		i0fvp((double)s_IntStrct_CA->SINSdata.CA_Half_Num * s_IntStrct_CA->SINSdata.nts, s_IntStrct_CA->SINSdata.Lat, Pos_in_mid);

		/*get pos-in at ending time*/
		i0fvp((double)s_IntStrct_CA->SINSdata.Num * s_IntStrct_CA->SINSdata.nts, s_IntStrct_CA->SINSdata.Lat, Pos_in_end);

		/*get Ts-matrix and quarters of in to n*/
		swiet = sin((double)s_IntStrct_CA->SINSdata.Num * s_IntStrct_CA->SINSdata.nts * NAVI_ETH_WIE);
		cwiet = cos((double)s_IntStrct_CA->SINSdata.Num * s_IntStrct_CA->SINSdata.nts * NAVI_ETH_WIE);
		cnin[0] = -swiet; cnin[3] = -sl * cwiet; cnin[6] = cl * cwiet;
		cnin[1] = cwiet; cnin[4] = -sl * swiet; cnin[7] = cl * swiet;
		cnin[2] = 0.0; cnin[5] = cl; cnin[8] = sl;
		Trans_Cnb2Qnb(cnin, qnin);

		/*step1: get the Tran_matrix of ib to in*/
		DoubleVectortoQnb(Pos_in_mid, Pos_in_end, s_IntStrct_CA->SINSdata.Pos_ib_mid_CA, s_IntStrct_CA->SINSdata.Pos_ib_end_CA, qinib);
		/*step2: get the Tran_matrix of ib to n，qni0 is quarters of in-to-n*/
		qmul(qnib, qnin, qinib);
		/*step2: get the Tran_matrix of b to n, qibb is quarters of b-to-ib*/
		qmul(s_IntStrct_CA->SINSdata.Qnb, qnib, s_IntStrct_CA->SINSdata.qibb_CA);
		/*ending: get attitude from quarters*/
		Diffusion_Qnb(s_IntStrct_CA->SINSdata.Qnb, s_IntStrct_CA->SINSdata.Cnb, s_IntStrct_CA->SINSdata.Cbn, s_IntStrct_CA->SINSdata.Att);

		memcpy(s_IntStrct_CA->SINSdata.Att_CA, s_IntStrct_CA->SINSdata.Att, sizeof(s_IntStrct_CA->SINSdata.Att_CA));
		memcpy(s_IntStrct_CA->SINSdata.Qnb_CA, s_IntStrct_CA->SINSdata.Qnb, sizeof(s_IntStrct_CA->SINSdata.Qnb_CA));
		memcpy(s_IntStrct_CA->SINSdata.Cnb_CA, s_IntStrct_CA->SINSdata.Cnb, sizeof(s_IntStrct_CA->SINSdata.Cnb_CA));
		memcpy(s_IntStrct_CA->SINSdata.Cbn_CA, s_IntStrct_CA->SINSdata.Cbn, sizeof(s_IntStrct_CA->SINSdata.Cbn_CA));
#ifdef Test
		/*test*/
		s_IntStrct_CA->SINSdata.Att[0] = s_IntStrct_CA->SINSdata.Att[0] + 0.0 / NAVI_RtoD;
		s_IntStrct_CA->SINSdata.Att[1] = s_IntStrct_CA->SINSdata.Att[1] + 0.0 / NAVI_RtoD;
		s_IntStrct_CA->SINSdata.Att[2] = s_IntStrct_CA->SINSdata.Att[2] + 0.0 / NAVI_RtoD;
		Diffusion_Att(s_IntStrct_CA->SINSdata.Att, s_IntStrct_CA->SINSdata.Cnb, s_IntStrct_CA->SINSdata.Cbn, s_IntStrct_CA->SINSdata.Qnb);
#endif
		/*Coarse_Align done*/
		return 1;
	}
	return 0;
}

bool_t Fine_Align(KALMANFILTER_ALIG* AligKfMat, INTERNAL* IntStrct_align)
{
	unsigned char cnt = 0;
	double ethwnie[3] = { 0.0,0.0,0.0 };
	double dv[3] = { 0.0,0.0,0.0 }, dvtmp[3] = { 0.0,0.0,0.0 }, wnin_temp[3] = { 0.0,0.0,0.0 };
	double atterr[3] = { 0.0,0.0,0.0 };
	if (!AligKfMat->anlgn_init_flg)
	{
		AligKfMat->anlgn_init_flg = 1;
		/*static base alignment, Venu = 0.0*/
		memset(IntStrct_align->SINSdata.Venu, 0, 3 * sizeof(double));
		Earth(&IntStrct_align->eth, IntStrct_align->SINSdata.Venu, IntStrct_align->SINSdata.Lat, IntStrct_align->SINSdata.Alt);
		self_align_kf_Init(AligKfMat);
		ethwnie[0] = -IntStrct_align->eth.wnie[0] * AligKfMat->ntstu * 0.5;
		ethwnie[1] = -IntStrct_align->eth.wnie[1] * AligKfMat->ntstu * 0.5;
		ethwnie[2] = -IntStrct_align->eth.wnie[2] * AligKfMat->ntstu * 0.5;
		AligKfMat->Ft[0] = 1.0;  AligKfMat->Ft[8] = 1.0;   AligKfMat->Ft[16] = 1.0;
		AligKfMat->Ft[24] = 1.0;  AligKfMat->Ft[32] = 1.0;   AligKfMat->Ft[40] = 1.0;
		AligKfMat->Ft[48] = 1.0;  AligKfMat->Ft[12] = -AligKfMat->ntstu;  AligKfMat->Ft[20] = -AligKfMat->ntstu;
		AligKfMat->Ft[1] = IntStrct_align->eth.wnie[2] * AligKfMat->ntstu;
		AligKfMat->Ft[2] = -IntStrct_align->eth.wnie[1] * AligKfMat->ntstu;
		AligKfMat->Ft[7] = -IntStrct_align->eth.wnie[2] * AligKfMat->ntstu;
		AligKfMat->Ft[14] = IntStrct_align->eth.wnie[1] * AligKfMat->ntstu;
		AligKfMat->Ft[22] = -IntStrct_align->eth.g * AligKfMat->ntstu;
		AligKfMat->Ft[28] = IntStrct_align->eth.g * AligKfMat->ntstu;
	}
	AligKfMat->sins_cnt++;
	ethwnie[0] = -IntStrct_align->eth.wnie[0] * AligKfMat->ntstu * 0.5;
	ethwnie[1] = -IntStrct_align->eth.wnie[1] * AligKfMat->ntstu * 0.5;
	ethwnie[2] = -IntStrct_align->eth.wnie[2] * AligKfMat->ntstu * 0.5;
	qmulv(IntStrct_align->SINSdata.Qnb, IntStrct_align->SINSdata.dvbm, dvtmp);
	rotv(ethwnie, dvtmp, dv);
	IntStrct_align->SINSdata.Venu[0] = IntStrct_align->SINSdata.Venu[0] + dv[0];
	IntStrct_align->SINSdata.Venu[1] = IntStrct_align->SINSdata.Venu[1] + dv[1];
	IntStrct_align->SINSdata.Venu[2] = IntStrct_align->SINSdata.Venu[2] + dv[2] - IntStrct_align->eth.g * AligKfMat->ntstu;
	wnin_temp[0] = IntStrct_align->eth.wnin[0] * AligKfMat->ntstu;
	wnin_temp[1] = IntStrct_align->eth.wnin[1] * AligKfMat->ntstu;
	wnin_temp[2] = IntStrct_align->eth.wnin[2] * AligKfMat->ntstu;
	qupdt2(IntStrct_align->SINSdata.Qnb, IntStrct_align->SINSdata.phim, wnin_temp);
	Kf_timeupdate(AligKfMat->Ft, AligKfMat->Xk, AligKfMat->Pxx, AligKfMat->Gk, AligKfMat->Qk, ALIG_DX, ALIG_DZ);

	if (0 == AligKfMat->sins_cnt % ALIG_SINS_CNT)
	{
		AligKfMat->Mea_flg = 1;
		AligKfMat->Zk[0] = IntStrct_align->SINSdata.Venu[0];
		AligKfMat->Zk[1] = IntStrct_align->SINSdata.Venu[1];
	}

	if (AligKfMat->Mea_flg)
	{
		AligKfMat->Mea_flg = 0;
		AligKfMat->matrix_inv_flg = Kf_measupdate(AligKfMat->Xk, AligKfMat->Pxx, AligKfMat->Rk, AligKfMat->Hk, AligKfMat->Kk, AligKfMat->Zk, ALIG_DX, ALIG_DZ);

		if (AligKfMat->matrix_inv_flg)
		{
			memset(AligKfMat->Pxx_State, 0, sizeof(AligKfMat->Pxx_State));
			/*方差矩阵对角线元素限幅
			for (i = 0; i < ALIG_DX; i++)
			{
				Pxx_Constrain(i,
					AligKfMat->Pxx,
					AligKfMat->Pxx_State,
					AligKfMat->Pxx_min,
					AligKfMat->Pxx_max,
					ALIG_DX);
				cnt = cnt + (unsigned char)AligKfMat->Pxx_State[i];
			}*/

			/*检查是否有某个对角线元素超限*/
			if (0 != cnt)
			{
				AligKfMat->Pxx_over_max_cnt++;
			}
			else
			{
				AligKfMat->Pxx_over_max_cnt = 0;
			}

			/*连续五次均大于上限就重启*/
			if (AligKfMat->Pxx_over_max_cnt > 5)
			{
				AligKfMat->Pxx_over_max_cnt = 0;
				AligKfMat->anlgn_init_flg = 0;
			}
			else
			{
				atterr[0] = AligKfMat->Xk[0] * ALIG_COEF_FB;
				atterr[1] = AligKfMat->Xk[1] * ALIG_COEF_FB;
				atterr[2] = AligKfMat->Xk[2] * ALIG_COEF_FB;
				qdelphi(IntStrct_align->SINSdata.Qnb, atterr);
				Diffusion_Qnb(IntStrct_align->SINSdata.Qnb, IntStrct_align->SINSdata.Cnb, IntStrct_align->SINSdata.Cbn, IntStrct_align->SINSdata.Att);
				AligKfMat->Xk[0] = AligKfMat->Xk[0] * (1.0 - ALIG_COEF_FB);
				AligKfMat->Xk[1] = AligKfMat->Xk[1] * (1.0 - ALIG_COEF_FB);
				AligKfMat->Xk[2] = AligKfMat->Xk[2] * (1.0 - ALIG_COEF_FB);

				IntStrct_align->SINSdata.Venu[0] = IntStrct_align->SINSdata.Venu[0] - AligKfMat->Xk[3] * ALIG_COEF_FB;
				IntStrct_align->SINSdata.Venu[1] = IntStrct_align->SINSdata.Venu[1] - AligKfMat->Xk[4] * ALIG_COEF_FB;
				AligKfMat->Xk[3] = AligKfMat->Xk[3] * (1.0 - ALIG_COEF_FB);
				AligKfMat->Xk[4] = AligKfMat->Xk[4] * (1.0 - ALIG_COEF_FB);
				/*需要清零*/
				AligKfMat->Xk[5] = 0.0;
				AligKfMat->Xk[6] = 0.0;
			}
		}
		else
		{
			/*矩阵不可逆，重启*/
			AligKfMat->anlgn_init_flg = 0;
		}
	}
#ifdef Test
	memcpy(AlignKf_Xk, AligKfMat->Xk, sizeof(AlignKf_Xk));
	AlignKf_PxxDiag[0] = AligKfMat->Pxx[0];
	AlignKf_PxxDiag[1] = AligKfMat->Pxx[8];
	AlignKf_PxxDiag[2] = AligKfMat->Pxx[16];
	AlignKf_PxxDiag[3] = AligKfMat->Pxx[24];
	AlignKf_PxxDiag[4] = AligKfMat->Pxx[32];
	AlignKf_PxxDiag[5] = AligKfMat->Pxx[40];
	AlignKf_PxxDiag[6] = AligKfMat->Pxx[48];
#endif // Test

	/*精对准计时结束，精对准完成*/
	if (IntStrct_align->SINSdata.Num >= IntStrct_align->SINSdata.DurNum_FA)
	{
		memcpy(IntStrct_align->SINSdata.Att_FA, IntStrct_align->SINSdata.Att, sizeof(IntStrct_align->SINSdata.Att_FA));
		memcpy(IntStrct_align->SINSdata.Qnb_FA, IntStrct_align->SINSdata.Qnb, sizeof(IntStrct_align->SINSdata.Qnb_FA));
		memcpy(IntStrct_align->SINSdata.Cnb_FA, IntStrct_align->SINSdata.Cnb, sizeof(IntStrct_align->SINSdata.Cnb_FA));
		memcpy(IntStrct_align->SINSdata.Cbn_FA, IntStrct_align->SINSdata.Cbn, sizeof(IntStrct_align->SINSdata.Cbn_FA));
		return 1;
	}
	return 0;
}

bool_t levelness_Align(KALMANFILTER_LVL* LvlKfMat, INTERNAL* IntStrct_align)
{
	unsigned char cnt = 0, i = 0;
	double dv[3] = { 0.0,0.0,0.0 }, wnin_temp[3] = { 0.0,0.0,0.0 };
	double atterr[3] = { 0.0,0.0,0.0 };
	if (!LvlKfMat->anlgn_init_flg)
	{
		LvlKfMat->anlgn_init_flg = 1;
		/*计算不水平度的时候将航向角清零*/
		IntStrct_align->SINSdata.Att[2] = 0.0;
		Diffusion_Att(
			IntStrct_align->SINSdata.Att,
			IntStrct_align->SINSdata.Cnb,
			IntStrct_align->SINSdata.Cbn,
			IntStrct_align->SINSdata.Qnb
		);
		/*static base alignment, Venu = 0.0*/
		memset(IntStrct_align->SINSdata.Venu, 0, 3 * sizeof(double));
		Earth(&IntStrct_align->eth,
			IntStrct_align->SINSdata.Venu,
			IntStrct_align->SINSdata.Lat,
			IntStrct_align->SINSdata.Alt);
		levelness_kf_Init(LvlKfMat);
		LvlKfMat->Ft[0] = 1.0;
		LvlKfMat->Ft[7] = 1.0;
		LvlKfMat->Ft[14] = 1.0;
		LvlKfMat->Ft[21] = 1.0;
		LvlKfMat->Ft[28] = 1.0;
		LvlKfMat->Ft[35] = 1.0;
		LvlKfMat->Ft[4] = -LvlKfMat->ntstu;
		LvlKfMat->Ft[11] = -LvlKfMat->ntstu;
		LvlKfMat->Ft[13] = -IntStrct_align->eth.g * LvlKfMat->ntstu;
		LvlKfMat->Ft[18] = IntStrct_align->eth.g * LvlKfMat->ntstu;
	}
	LvlKfMat->sins_cnt++;
	qmulv(IntStrct_align->SINSdata.Qnb, IntStrct_align->SINSdata.dvbm, dv);
	IntStrct_align->SINSdata.Venu[0] = IntStrct_align->SINSdata.Venu[0] + dv[0];
	IntStrct_align->SINSdata.Venu[1] = IntStrct_align->SINSdata.Venu[1] + dv[1];
	IntStrct_align->SINSdata.Venu[2] = IntStrct_align->SINSdata.Venu[2] + dv[2] - IntStrct_align->eth.g * LvlKfMat->ntstu;
	qupdt2(IntStrct_align->SINSdata.Qnb, IntStrct_align->SINSdata.phim, wnin_temp);
	Diffusion_Qnb(
		IntStrct_align->SINSdata.Qnb,
		IntStrct_align->SINSdata.Cnb,
		IntStrct_align->SINSdata.Cbn,
		IntStrct_align->SINSdata.Att
	);

	/*模型改进，状态向量中的陀螺零偏修改为弹体系的零偏*/
	LvlKfMat->Ft[4] = -1.0 * IntStrct_align->SINSdata.Cnb[0] * LvlKfMat->ntstu;
	LvlKfMat->Ft[5] = -1.0 * IntStrct_align->SINSdata.Cnb[1] * LvlKfMat->ntstu;
	LvlKfMat->Ft[10] = -1.0 * IntStrct_align->SINSdata.Cnb[3] * LvlKfMat->ntstu;
	LvlKfMat->Ft[11] = -1.0 * IntStrct_align->SINSdata.Cnb[4] * LvlKfMat->ntstu;

	Kf_timeupdate(
		LvlKfMat->Ft, LvlKfMat->Xk,
		LvlKfMat->Pxx, LvlKfMat->Gk,
		LvlKfMat->Qk, LVL_DX, LVL_DZ);

	LvlKfMat->Mea_flg = 1;
	LvlKfMat->Zk[0] = IntStrct_align->SINSdata.Venu[0];
	LvlKfMat->Zk[1] = IntStrct_align->SINSdata.Venu[1];

	if (LvlKfMat->Mea_flg)
	{
		LvlKfMat->Mea_flg = 0;
		LvlKfMat->matrix_inv_flg = Kf_measupdate(
			LvlKfMat->Xk, LvlKfMat->Pxx,
			LvlKfMat->Rk, LvlKfMat->Hk,
			LvlKfMat->Kk, LvlKfMat->Zk,
			LVL_DX, LVL_DZ);

#ifdef Test
		memcpy(LevelKf_Xk, LvlKfMat->Xk, sizeof(LevelKf_Xk));
		LevelKf_PxxDiag[0] = LvlKfMat->Pxx[0];
		LevelKf_PxxDiag[1] = LvlKfMat->Pxx[7];
		LevelKf_PxxDiag[2] = LvlKfMat->Pxx[14];
		LevelKf_PxxDiag[3] = LvlKfMat->Pxx[21];
		LevelKf_PxxDiag[4] = LvlKfMat->Pxx[28];
		LevelKf_PxxDiag[5] = LvlKfMat->Pxx[35];
#endif // Test

		/*检查矩阵是否可逆*/
		if (LvlKfMat->matrix_inv_flg)
		{
			memset(LvlKfMat->Pxx_State, 0, sizeof(LvlKfMat->Pxx_State));
			/*方差矩阵对角线元素限幅*/
			for (i = 0; i < LVL_DX; i++)
			{
				Pxx_Constrain(i,
					LvlKfMat->Pxx,
					LvlKfMat->Pxx_State,
					LvlKfMat->Pxx_min,
					LvlKfMat->Pxx_max,
					LVL_DX);
				cnt = cnt + (unsigned char)LvlKfMat->Pxx_State[i];
			}
			/*检查是否有某个对角线元素超限*/
			if (0 != cnt)
			{
				LvlKfMat->Pxx_over_max_cnt++;
			}
			else
			{
				LvlKfMat->Pxx_over_max_cnt = 0;
			}

			/*若连续5次超限就重启滤波器*/
			if (LvlKfMat->Pxx_over_max_cnt > 5)
			{
				/*连续五次均大于上限就重启*/
				LvlKfMat->Pxx_over_max_cnt = 0;
				LvlKfMat->anlgn_init_flg = 0;
			}
			else
			{
				/*姿态修正*/
				atterr[0] = LvlKfMat->Xk[0] * LVL_COEF_FB;
				atterr[1] = LvlKfMat->Xk[1] * LVL_COEF_FB;
				qdelphi(IntStrct_align->SINSdata.Qnb, atterr);
				Diffusion_Qnb(
					IntStrct_align->SINSdata.Qnb,
					IntStrct_align->SINSdata.Cnb,
					IntStrct_align->SINSdata.Cbn,
					IntStrct_align->SINSdata.Att
				);
				IntStrct_align->SINSdata.Att[2] = 0.0;
				Diffusion_Att(
					IntStrct_align->SINSdata.Att,
					IntStrct_align->SINSdata.Cnb,
					IntStrct_align->SINSdata.Cbn,
					IntStrct_align->SINSdata.Qnb
				);

				LvlKfMat->Xk[0] = LvlKfMat->Xk[0] * (1.0 - LVL_COEF_FB);
				LvlKfMat->Xk[1] = LvlKfMat->Xk[1] * (1.0 - LVL_COEF_FB);

				/*速度修正*/
				IntStrct_align->SINSdata.Venu[0] = IntStrct_align->SINSdata.Venu[0] - LvlKfMat->Xk[2] * LVL_COEF_FB;
				IntStrct_align->SINSdata.Venu[1] = IntStrct_align->SINSdata.Venu[1] - LvlKfMat->Xk[3] * LVL_COEF_FB;
				LvlKfMat->Xk[2] = LvlKfMat->Xk[2] * (1.0 - LVL_COEF_FB);
				LvlKfMat->Xk[3] = LvlKfMat->Xk[3] * (1.0 - LVL_COEF_FB);

				/*零偏修正*/
				IntStrct_align->SINSdata.Inseb[0] += IntStrct_align->SINSdata.Cbn[0] * LvlKfMat->Xk[4] + IntStrct_align->SINSdata.Cbn[1] * LvlKfMat->Xk[5];
				IntStrct_align->SINSdata.Inseb[1] += IntStrct_align->SINSdata.Cbn[3] * LvlKfMat->Xk[4] + IntStrct_align->SINSdata.Cbn[4] * LvlKfMat->Xk[5];
				LvlKfMat->Xk[4] = 0.0;
				LvlKfMat->Xk[5] = 0.0;
			}
		}
		else
		{
			/*矩阵不可逆，重启*/
			LvlKfMat->anlgn_init_flg = 0;
			return 0;
		}
	}

	if (!LvlKfMat->eb_z_ready_flg)
	{
		LvlKfMat->mean_cnt++;
		if (LvlKfMat->mean_cnt <= (unsigned int)(LVL_MEAN_DURATION * IntStrct_align->SINSdata.Freq_IMU))
		{
			IntStrct_align->SINSdata.mean_omg_CA[0] += IntStrct_align->SINSdata.OmgXYZ[0];
			IntStrct_align->SINSdata.mean_omg_CA[1] += IntStrct_align->SINSdata.OmgXYZ[1];
			IntStrct_align->SINSdata.mean_omg_CA[2] += IntStrct_align->SINSdata.OmgXYZ[2];
			if (LvlKfMat->mean_cnt == (unsigned int)((LVL_MEAN_DURATION * IntStrct_align->SINSdata.Freq_IMU)))
			{
				IntStrct_align->SINSdata.mean_omg_CA[0] = IntStrct_align->SINSdata.mean_omg_CA[0] / LvlKfMat->mean_cnt;
				IntStrct_align->SINSdata.mean_omg_CA[1] = IntStrct_align->SINSdata.mean_omg_CA[1] / LvlKfMat->mean_cnt;
				IntStrct_align->SINSdata.mean_omg_CA[2] = IntStrct_align->SINSdata.mean_omg_CA[2] / LvlKfMat->mean_cnt;
				//IntStrct_align->SINSdata.mean_omg_CA[0] = 0.0;
				//IntStrct_align->SINSdata.mean_omg_CA[1] = 0.0;
				//IntStrct_align->SINSdata.mean_omg_CA[2] = 0.0;
				LvlKfMat->mean_cnt = 0;
				LvlKfMat->eb_z_ready_flg = 1;
			}
		}
	}
#ifdef Test
	//if(LvlKfMat->eb_z_ready_flg)
	//{
	//	LvlKfMat->eb_z_ready_flg = 0;
	//}
#endif // Test
	if (IntStrct_align->SINSdata.Num >= IntStrct_align->SINSdata.DurNum_FA)
	{
		IntStrct_align->SINSdata.Inseb[2] = IntStrct_align->SINSdata.mean_omg_CA[2];

		IntStrct_align->SINSdata.Att_FA[0] = IntStrct_align->SINSdata.Att[0];
		IntStrct_align->SINSdata.Att_FA[1] = IntStrct_align->SINSdata.Att[1];
		IntStrct_align->SINSdata.Att_FA[2] = IntStrct_align->SINSdata.Att_CA[2];
		Diffusion_Att(
			IntStrct_align->SINSdata.Att_FA,
			IntStrct_align->SINSdata.Cnb_FA,
			IntStrct_align->SINSdata.Cbn_FA,
			IntStrct_align->SINSdata.Qnb_FA
		);
		memcpy(IntStrct_align->SINSdata.Att, IntStrct_align->SINSdata.Att_FA, sizeof(IntStrct_align->SINSdata.Att));
		memcpy(IntStrct_align->SINSdata.Qnb, IntStrct_align->SINSdata.Qnb_FA, sizeof(IntStrct_align->SINSdata.Qnb));
		memcpy(IntStrct_align->SINSdata.Cnb, IntStrct_align->SINSdata.Cnb_FA, sizeof(IntStrct_align->SINSdata.Cnb));
		memcpy(IntStrct_align->SINSdata.Cbn, IntStrct_align->SINSdata.Cbn_FA, sizeof(IntStrct_align->SINSdata.Cbn));
		return 1;
	}
	return 0;
}

void Earth(EARTH* eth, double* Venu, double Lat, double Alt)
{
	eth->sl = sin(Lat); eth->cl = cos(Lat); eth->tl = eth->sl / Safe_Den(eth->cl);
	eth->sl2 = eth->sl * eth->sl; eth->sl4 = eth->sl2 * eth->sl2;
	eth->RN = NAVI_GLVRE / Safe_Den(Safe_sqrt(1.0 - NAVI_GLVE2 * eth->sl2));
	eth->RNh = eth->RN + Alt; eth->clRNh = eth->cl * eth->RNh;
	eth->RMh = eth->RN * (1 - NAVI_GLVE2) / Safe_Den(1 - NAVI_GLVE2 * eth->sl2) + Alt;
	eth->wnie[0] = 0.0; eth->wnie[1] = NAVI_ETH_WIE * eth->cl; eth->wnie[2] = NAVI_ETH_WIE * eth->sl;
	eth->wnen[0] = -Venu[1] / Safe_Den(eth->RMh); eth->wnen[1] = Venu[0] / Safe_Den(eth->RNh); eth->wnen[2] = eth->wnen[1] * eth->tl;
	eth->wnin[0] = eth->wnen[0]; eth->wnin[1] = eth->wnie[1] + eth->wnen[1]; eth->wnin[2] = eth->wnie[2] + eth->wnen[2];
	eth->wnien[0] = eth->wnin[0]; eth->wnien[1] = eth->wnie[1] + eth->wnin[1]; eth->wnien[2] = eth->wnie[2] + eth->wnin[2];
	eth->g = NAVI_G0 * (1 + 5.27094e-3 * eth->sl2 + 2.32718e-5 * eth->sl4) - 3.086e-6 * Alt;
	eth->Gravity_n[0] = 0.0;
	eth->Gravity_n[1] = 0.0;
	eth->Gravity_n[2] = -1.0 * eth->g;
	eth->gcc[0] = eth->wnien[2] * Venu[1] - eth->wnien[1] * Venu[2] + eth->Gravity_n[0];
	eth->gcc[1] = eth->wnien[0] * Venu[2] - eth->wnien[2] * Venu[0] + eth->Gravity_n[1];
	eth->gcc[2] = eth->wnien[1] * Venu[0] - eth->wnien[0] * Venu[1] + eth->Gravity_n[2];
}

void sins_update(INTERNAL* s_IntStrct_SINS, double* Avp0)
{
	double nts2 = s_IntStrct_SINS->SINSdata.nts * 0.5, tmp[3] = { 0.0,0.0,0.0 }, Vel_mid[3] = { 0.0,0.0,0.0 },
		Pos_mid[3] = { 0.0,0.0,0.0 }, wnin_temp[3] = { 0.0,0.0,0.0 };

	if (s_IntStrct_SINS->SINSdata.SINS_First_flg)
	{
		s_IntStrct_SINS->SINSdata.Num = 0;
		s_IntStrct_SINS->SINSdata.SINS_First_flg = 0;
		memcpy(s_IntStrct_SINS->SINSdata.Att, s_IntStrct_SINS->SINSdata.Att_FA, 3 * sizeof(double));
		memcpy(s_IntStrct_SINS->SINSdata.Qnb, s_IntStrct_SINS->SINSdata.Qnb_FA, 4 * sizeof(double));
		memcpy(s_IntStrct_SINS->SINSdata.Cnb, s_IntStrct_SINS->SINSdata.Cnb_FA, 9 * sizeof(double));
		memcpy(s_IntStrct_SINS->SINSdata.Cbn, s_IntStrct_SINS->SINSdata.Cbn_FA, 9 * sizeof(double));
		memcpy(s_IntStrct_SINS->SINSdata.Att_no_fix, s_IntStrct_SINS->SINSdata.Att_FA, 3 * sizeof(double));
		memcpy(s_IntStrct_SINS->SINSdata.Qnb_no_fix, s_IntStrct_SINS->SINSdata.Qnb_FA, 4 * sizeof(double));
		memcpy(s_IntStrct_SINS->SINSdata.Cnb_no_fix, s_IntStrct_SINS->SINSdata.Cnb_FA, 9 * sizeof(double));
		memcpy(s_IntStrct_SINS->SINSdata.Cbn_no_fix, s_IntStrct_SINS->SINSdata.Cbn_FA, 9 * sizeof(double));
		memcpy(s_IntStrct_SINS->SINSdata.Venu, &Avp0[3], 3 * sizeof(double));
		s_IntStrct_SINS->SINSdata.Lat = Avp0[6]; s_IntStrct_SINS->SINSdata.Lon = Avp0[7]; s_IntStrct_SINS->SINSdata.Alt = Avp0[8];
		Earth(&s_IntStrct_SINS->eth, s_IntStrct_SINS->SINSdata.Venu, s_IntStrct_SINS->SINSdata.Lat, s_IntStrct_SINS->SINSdata.Alt);
		s_IntStrct_SINS->NaviKfMat.Error_Code = SINS_PROCESSING;/*惯性导航状态标识*/
		if (s_IntStrct_SINS->SINSdata.Num_SINS >= 1)
		{
			s_IntStrct_SINS->NaviKfMat.Error_Code = SINS_RESET;/*惯性导航重置*/
		}
#ifdef ZNPZ_INS
		for (i = 0; i < 3; i++)
		{
			s_IntStrct_SINS->SINSdata.phim[i] += s_IntStrct_SINS->SINSdata.IMUData_Accumlator[i] * s_IntStrct_SINS->SINSdata.nts;
			s_IntStrct_SINS->SINSdata.dvbm[i] += s_IntStrct_SINS->SINSdata.IMUData_Accumlator[i + 3] * s_IntStrct_SINS->SINSdata.nts;
			s_IntStrct_SINS->SINSdata.OmgXYZ[i] += s_IntStrct_SINS->SINSdata.IMUData_Accumlator[i];
			s_IntStrct_SINS->SINSdata.AccXYZ[i] += s_IntStrct_SINS->SINSdata.IMUData_Accumlator[i + 3];
		}
		memset(s_IntStrct_SINS->SINSdata.IMUData_Accumlator, 0, 6 * sizeof(double));
#endif
	}
	s_IntStrct_SINS->SINSdata.Num_SINS++;
	s_IntStrct_SINS->NaviKfMat.Pulse_Cycle_Count++;
	s_IntStrct_SINS->NaviKfMat.Data_Cycle_Count++;
	s_IntStrct_SINS->NaviKfMat.LCT_Flg_Cycle_Count++;
	if (0xFFFFFFFF == s_IntStrct_SINS->SINSdata.Num_SINS)
	{
		s_IntStrct_SINS->SINSdata.Num_SINS = 0x0000000F;
	}
	/*计算中间时刻速度和位置，用于计算相关地球参数*/
	Vel_mid[0] = s_IntStrct_SINS->SINSdata.Venu[0] + s_IntStrct_SINS->SINSdata.Acc_n[0] * nts2;
	Vel_mid[1] = s_IntStrct_SINS->SINSdata.Venu[1] + s_IntStrct_SINS->SINSdata.Acc_n[1] * nts2;
	Vel_mid[2] = s_IntStrct_SINS->SINSdata.Venu[2] + s_IntStrct_SINS->SINSdata.Acc_n[2] * nts2;
	Pos_mid[0] = s_IntStrct_SINS->SINSdata.Lat + Vel_mid[1] / s_IntStrct_SINS->eth.RMh * nts2;
	Pos_mid[1] = s_IntStrct_SINS->SINSdata.Lon + Vel_mid[0] / s_IntStrct_SINS->eth.clRNh * nts2;
	Pos_mid[2] = s_IntStrct_SINS->SINSdata.Alt + Vel_mid[2] * nts2;
	Earth(&s_IntStrct_SINS->eth, Vel_mid, Pos_mid[0], Pos_mid[2]);

	/*Step1: 速度更新计算*/
	qmulv(s_IntStrct_SINS->SINSdata.Qnb, s_IntStrct_SINS->SINSdata.AccXYZ, s_IntStrct_SINS->SINSdata.sfn);
	wnin_temp[0] = -s_IntStrct_SINS->eth.wnin[0] * nts2;
	wnin_temp[1] = -s_IntStrct_SINS->eth.wnin[1] * nts2;
	wnin_temp[2] = -s_IntStrct_SINS->eth.wnin[2] * nts2;
	rotv(wnin_temp, s_IntStrct_SINS->SINSdata.sfn, tmp);
	s_IntStrct_SINS->SINSdata.Acc_n[0] = tmp[0] + s_IntStrct_SINS->eth.gcc[0];
	s_IntStrct_SINS->SINSdata.Acc_n[1] = tmp[1] + s_IntStrct_SINS->eth.gcc[1];
	s_IntStrct_SINS->SINSdata.Acc_n[2] = tmp[2] + s_IntStrct_SINS->eth.gcc[2];
	s_IntStrct_SINS->SINSdata.Venu_latest[0] = s_IntStrct_SINS->SINSdata.Venu[0] + s_IntStrct_SINS->SINSdata.Acc_n[0] * s_IntStrct_SINS->SINSdata.nts;
	s_IntStrct_SINS->SINSdata.Venu_latest[1] = s_IntStrct_SINS->SINSdata.Venu[1] + s_IntStrct_SINS->SINSdata.Acc_n[1] * s_IntStrct_SINS->SINSdata.nts;
	s_IntStrct_SINS->SINSdata.Venu_latest[2] = s_IntStrct_SINS->SINSdata.Venu[2] + s_IntStrct_SINS->SINSdata.Acc_n[2] * s_IntStrct_SINS->SINSdata.nts;
	s_IntStrct_SINS->SINSdata.Vel = norm3(s_IntStrct_SINS->SINSdata.Venu_latest);

	/*Step2: 位置更新计算*/
	s_IntStrct_SINS->SINSdata.Lat += (s_IntStrct_SINS->SINSdata.Venu[1] + s_IntStrct_SINS->SINSdata.Venu_latest[1]) / s_IntStrct_SINS->eth.RMh * 0.5 * s_IntStrct_SINS->SINSdata.nts;
	s_IntStrct_SINS->SINSdata.Lon += (s_IntStrct_SINS->SINSdata.Venu[0] + s_IntStrct_SINS->SINSdata.Venu_latest[0]) / s_IntStrct_SINS->eth.clRNh * 0.5 * s_IntStrct_SINS->SINSdata.nts;
	s_IntStrct_SINS->SINSdata.Alt += (s_IntStrct_SINS->SINSdata.Venu[2] + s_IntStrct_SINS->SINSdata.Venu_latest[2]) * 0.5 * s_IntStrct_SINS->SINSdata.nts;
	s_IntStrct_SINS->SINSdata.Venu[0] = s_IntStrct_SINS->SINSdata.Venu_latest[0];
	s_IntStrct_SINS->SINSdata.Venu[1] = s_IntStrct_SINS->SINSdata.Venu_latest[1];
	s_IntStrct_SINS->SINSdata.Venu[2] = s_IntStrct_SINS->SINSdata.Venu_latest[2];

	/*Step3: 姿态更新计算*/
	wnin_temp[0] = s_IntStrct_SINS->eth.wnin[0] * s_IntStrct_SINS->SINSdata.nts;
	wnin_temp[1] = s_IntStrct_SINS->eth.wnin[1] * s_IntStrct_SINS->SINSdata.nts;
	wnin_temp[2] = s_IntStrct_SINS->eth.wnin[2] * s_IntStrct_SINS->SINSdata.nts;
	qupdt2(s_IntStrct_SINS->SINSdata.Qnb, s_IntStrct_SINS->SINSdata.phim, wnin_temp);
	qupdt2(s_IntStrct_SINS->SINSdata.Qnb_no_fix, s_IntStrct_SINS->SINSdata.phim, wnin_temp);
	Diffusion_Qnb(s_IntStrct_SINS->SINSdata.Qnb, s_IntStrct_SINS->SINSdata.Cnb, s_IntStrct_SINS->SINSdata.Cbn, s_IntStrct_SINS->SINSdata.Att);
	Diffusion_Qnb(s_IntStrct_SINS->SINSdata.Qnb_no_fix, s_IntStrct_SINS->SINSdata.Cnb_no_fix, s_IntStrct_SINS->SINSdata.Cbn_no_fix, s_IntStrct_SINS->SINSdata.Att_no_fix);
}

void self_align_kf_Init(KALMANFILTER_ALIG* AligKfMat)
{
	/*matrix zero setting*/
	memset(AligKfMat->Ft, 0, sizeof(AligKfMat->Ft));
	memset(AligKfMat->Qk, 0, sizeof(AligKfMat->Qk));
	memset(AligKfMat->Gk, 0, sizeof(AligKfMat->Gk));
	memset(AligKfMat->Hk, 0, sizeof(AligKfMat->Hk));
	memset(AligKfMat->Kk, 0, sizeof(AligKfMat->Kk));
	memset(AligKfMat->Pxx, 0, sizeof(AligKfMat->Pxx));
	memset(AligKfMat->Rk, 0, sizeof(AligKfMat->Rk));
	memset(AligKfMat->Xk, 0, sizeof(AligKfMat->Xk));
	memset(AligKfMat->Zk, 0, sizeof(AligKfMat->Zk));

	/*量测噪声*/
	AligKfMat->Rk[0] = ALIG_KF_VELMEA_XY * ALIG_KF_VELMEA_XY;
	AligKfMat->Rk[3] = ALIG_KF_VELMEA_XY * ALIG_KF_VELMEA_XY;
	/*系统噪声*/
	AligKfMat->Qk[0] = NAVI_KF_WEB * NAVI_KF_WEB * AligKfMat->ntstu * 0.0001;
	AligKfMat->Qk[8] = NAVI_KF_WEB * NAVI_KF_WEB * AligKfMat->ntstu * 0.0001;
	AligKfMat->Qk[16] = NAVI_KF_WEB * NAVI_KF_WEB * AligKfMat->ntstu * 0.0001;
	AligKfMat->Qk[24] = AligKfMat->Rk[0] * ALIG_KF_Rk_to_Qk;
	AligKfMat->Qk[32] = AligKfMat->Rk[3] * ALIG_KF_Rk_to_Qk;
	AligKfMat->Qk[40] = 0.0;
	AligKfMat->Qk[48] = 0.0;
	/*系统噪声转换矩阵*/
	AligKfMat->Gk[0] = 1.0; AligKfMat->Gk[8] = 1.0; AligKfMat->Gk[16] = 1.0;
	AligKfMat->Gk[24] = 1.0; AligKfMat->Gk[32] = 1.0; AligKfMat->Gk[40] = 1.0;
	AligKfMat->Gk[48] = 1.0;
	/*量测矩阵*/
	AligKfMat->Hk[3] = 1.0; AligKfMat->Hk[11] = 1.0;
	/*协方差矩阵对角线*/
	AligKfMat->Pxx[0] = ALIG_Pxx_PHI_EN;
	AligKfMat->Pxx[8] = ALIG_Pxx_PHI_EN;
	AligKfMat->Pxx[16] = ALIG_Pxx_PHI_U;
	AligKfMat->Pxx[24] = ALIG_Pxx_VEL_EN;
	AligKfMat->Pxx[32] = ALIG_Pxx_VEL_EN;
	AligKfMat->Pxx[40] = ALIG_Pxx_EB * 10000.0;
	AligKfMat->Pxx[48] = ALIG_Pxx_EB * 10000.0;
	/*方差矩阵对角线元素下限设置*/
	AligKfMat->Pxx_min[0] = ALIG_Pxx_MIN_PHI_EN;       /*东向误差角方差*/
	AligKfMat->Pxx_min[1] = ALIG_Pxx_MIN_PHI_EN;	   /*北向误差角方差*/
	AligKfMat->Pxx_min[2] = ALIG_Pxx_MIN_PHI_U;        /*天向误差角方差*/
	AligKfMat->Pxx_min[3] = ALIG_Pxx_MIN_VEL_EN;	   /*东向速度误差方差*/
	AligKfMat->Pxx_min[4] = ALIG_Pxx_MIN_VEL_EN;	   /*北向速度误差方差*/
	AligKfMat->Pxx_min[5] = ALIG_Pxx_MIN_EB_N;		   /*陀螺等效东向零偏方差*/
	AligKfMat->Pxx_min[6] = ALIG_Pxx_MIN_EB_U;         /*陀螺等效北向零偏方差*/
	/*方差矩阵对角线元素上限设置*/
	AligKfMat->Pxx_max[0] = 1000.0 * AligKfMat->Pxx[0];
	AligKfMat->Pxx_max[1] = 1000.0 * AligKfMat->Pxx[8];
	AligKfMat->Pxx_max[2] = 1000.0 * AligKfMat->Pxx[16];
	AligKfMat->Pxx_max[3] = 1000.0 * AligKfMat->Pxx[24];
	AligKfMat->Pxx_max[4] = 1000.0 * AligKfMat->Pxx[32];
	AligKfMat->Pxx_max[5] = 1000.0 * AligKfMat->Pxx[40];
	AligKfMat->Pxx_max[6] = 1000.0 * AligKfMat->Pxx[48];

}

void levelness_kf_Init(KALMANFILTER_LVL* LvlKfMat)
{
	double tmp = 50000.0;
	/*matrix zero setting*/
	memset(LvlKfMat->Ft, 0, sizeof(LvlKfMat->Ft));
	memset(LvlKfMat->Qk, 0, sizeof(LvlKfMat->Qk));
	memset(LvlKfMat->Gk, 0, sizeof(LvlKfMat->Gk));
	memset(LvlKfMat->Hk, 0, sizeof(LvlKfMat->Hk));
	memset(LvlKfMat->Kk, 0, sizeof(LvlKfMat->Kk));
	memset(LvlKfMat->Pxx, 0, sizeof(LvlKfMat->Pxx));
	memset(LvlKfMat->Rk, 0, sizeof(LvlKfMat->Rk));
	memset(LvlKfMat->Xk, 0, sizeof(LvlKfMat->Xk));
	memset(LvlKfMat->Zk, 0, sizeof(LvlKfMat->Zk));

	/*量测噪声*/
	LvlKfMat->Rk[0] = LVL_KF_VELMEA_XY * LVL_KF_VELMEA_XY;
	LvlKfMat->Rk[3] = LVL_KF_VELMEA_XY * LVL_KF_VELMEA_XY;
	/*系统噪声*/
	LvlKfMat->Qk[0] = LVL_Qk_PHI_EN * LvlKfMat->ntstu * tmp;
	LvlKfMat->Qk[7] = LVL_Qk_PHI_EN * LvlKfMat->ntstu * tmp;
	LvlKfMat->Qk[14] = LvlKfMat->Rk[0] * LVL_KF_Rk_to_Qk;
	LvlKfMat->Qk[21] = LvlKfMat->Rk[3] * LVL_KF_Rk_to_Qk;
	LvlKfMat->Qk[28] = 0.0;
	LvlKfMat->Qk[35] = 0.0;
	/*系统噪声转换矩阵*/
	LvlKfMat->Gk[0] = 1.0;
	LvlKfMat->Gk[7] = 1.0;
	LvlKfMat->Gk[14] = 1.0;
	LvlKfMat->Gk[21] = 1.0;
	LvlKfMat->Gk[28] = 1.0;
	LvlKfMat->Gk[35] = 1.0;
	/*量测矩阵*/
	LvlKfMat->Hk[2] = 1.0;
	LvlKfMat->Hk[9] = 1.0;
	/*协方差矩阵对角线*/
	LvlKfMat->Pxx[0] = LVL_Pxx_PHI_EN;
	LvlKfMat->Pxx[7] = LVL_Pxx_PHI_EN;
	LvlKfMat->Pxx[14] = LVL_Pxx_VEL_EN;
	LvlKfMat->Pxx[21] = LVL_Pxx_VEL_EN;
	LvlKfMat->Pxx[28] = LVL_Pxx_EB;
	LvlKfMat->Pxx[35] = LVL_Pxx_EB;
	/*方差矩阵对角线元素下限设置*/
	LvlKfMat->Pxx_min[0] = LVL_Pxx_MIN_PHI_EN;     /*东向误差角方差*/
	LvlKfMat->Pxx_min[1] = LVL_Pxx_MIN_PHI_EN;	   /*北向误差角方差*/
	LvlKfMat->Pxx_min[2] = LVL_Pxx_MIN_VEL_EN;     /*天向误差角方差*/
	LvlKfMat->Pxx_min[3] = LVL_Pxx_MIN_VEL_EN;	   /*东向速度误差方差*/
	LvlKfMat->Pxx_min[4] = LVL_Pxx_MIN_EB_EN;	   /*陀螺等效东向零偏方差*/
	LvlKfMat->Pxx_min[5] = LVL_Pxx_MIN_EB_EN;	   /*陀螺等效北向零偏方差*/
	/*方差矩阵对角线元素上限设置*/
	LvlKfMat->Pxx_max[0] = 1000.0 * LVL_Pxx_PHI_EN;
	LvlKfMat->Pxx_max[1] = 1000.0 * LVL_Pxx_PHI_EN;
	LvlKfMat->Pxx_max[2] = 1000.0 * LVL_Pxx_VEL_EN;
	LvlKfMat->Pxx_max[3] = 1000.0 * LVL_Pxx_VEL_EN;
	LvlKfMat->Pxx_max[4] = 1000.0 * LVL_Pxx_EB;
	LvlKfMat->Pxx_max[5] = 1000.0 * LVL_Pxx_EB;
}

void trans_align_kf_Init(KALMANFILTER_TRANSFER_ALIG* TA_kfMat)
{
	double pxx_eb = NAVI_MIN_Pxx_EB * 100.0;
	double pxx_db = NAVI_MIN_Pxx_DB * 10000.0;

	/*matrix zero setting*/
	memset(TA_kfMat->Ft, 0, sizeof(TA_kfMat->Ft));
	memset(TA_kfMat->Qk, 0, sizeof(TA_kfMat->Qk));
	memset(TA_kfMat->Gk, 0, sizeof(TA_kfMat->Gk));
	memset(TA_kfMat->Hk, 0, sizeof(TA_kfMat->Hk));
	memset(TA_kfMat->Kk, 0, sizeof(TA_kfMat->Kk));
	memset(TA_kfMat->Pxx, 0, sizeof(TA_kfMat->Pxx));
	memset(TA_kfMat->Rk, 0, sizeof(TA_kfMat->Rk));
	memset(TA_kfMat->Xk, 0, sizeof(TA_kfMat->Xk));
	memset(TA_kfMat->Zk, 0, sizeof(TA_kfMat->Zk));

	TA_kfMat->Pxx_Diag_Ini[0]  = NAVI_KF_DA * NAVI_KF_DA;
	TA_kfMat->Pxx_Diag_Ini[1]  = NAVI_KF_DA * NAVI_KF_DA;
	TA_kfMat->Pxx_Diag_Ini[2]  = NAVI_KF_DA * NAVI_KF_DA;
	TA_kfMat->Pxx_Diag_Ini[3]  = NAVI_KF_DV * NAVI_KF_DV;
	TA_kfMat->Pxx_Diag_Ini[4]  = NAVI_KF_DV * NAVI_KF_DV;
	TA_kfMat->Pxx_Diag_Ini[5]  = NAVI_KF_DV * NAVI_KF_DV;
	TA_kfMat->Pxx_Diag_Ini[6]  = pxx_eb;
	TA_kfMat->Pxx_Diag_Ini[7]  = pxx_eb;
	TA_kfMat->Pxx_Diag_Ini[8]  = pxx_eb;
	TA_kfMat->Pxx_Diag_Ini[9]  = pxx_db;
	TA_kfMat->Pxx_Diag_Ini[10] = pxx_db;
	TA_kfMat->Pxx_Diag_Ini[11] = pxx_db;
	TA_kfMat->Pxx_Diag_Ini[12] = TA_INSTALL_ERROR * TA_INSTALL_ERROR;
	TA_kfMat->Pxx_Diag_Ini[13] = TA_INSTALL_ERROR * TA_INSTALL_ERROR;
	TA_kfMat->Pxx_Diag_Ini[14] = TA_INSTALL_ERROR * TA_INSTALL_ERROR;

	TA_kfMat->Pxx_Diag_Ini[0]  = 0.0304617419786709;
	TA_kfMat->Pxx_Diag_Ini[1]  = 0.0304617419786709;
	TA_kfMat->Pxx_Diag_Ini[2]  = 0.0304617419786709;
	TA_kfMat->Pxx_Diag_Ini[3]  = 100.0;
	TA_kfMat->Pxx_Diag_Ini[4]  = 100.0;
	TA_kfMat->Pxx_Diag_Ini[5]  = 100.0;
	TA_kfMat->Pxx_Diag_Ini[6]  = 8.46159499407524e-12;
	TA_kfMat->Pxx_Diag_Ini[7]  = 8.46159499407524e-12;
	TA_kfMat->Pxx_Diag_Ini[8]  = 8.46159499407524e-12;
	TA_kfMat->Pxx_Diag_Ini[9]  = 3.09921525287378e-06;
	TA_kfMat->Pxx_Diag_Ini[10] = 3.09921525287378e-06;
	TA_kfMat->Pxx_Diag_Ini[11] = 3.09921525287378e-06;
	TA_kfMat->Pxx_Diag_Ini[12] = 0.0304617419786709;
	TA_kfMat->Pxx_Diag_Ini[13] = 0.0304617419786709;
	TA_kfMat->Pxx_Diag_Ini[14] = 0.0304617419786709;


	TA_kfMat->Gk[0] = 1.0; TA_kfMat->Gk[16] = 1.0; TA_kfMat->Gk[32] = 1.0; TA_kfMat->Gk[48] = 1.0; TA_kfMat->Gk[64] = 1.0;
	TA_kfMat->Gk[80] = 1.0; TA_kfMat->Gk[96] = 1.0; TA_kfMat->Gk[112] = 1.0; TA_kfMat->Gk[128] = 1.0; TA_kfMat->Gk[144] = 1.0;
	TA_kfMat->Gk[160] = 1.0; TA_kfMat->Gk[176] = 1.0; TA_kfMat->Gk[192] = 1.0; TA_kfMat->Gk[208] = 1.0; TA_kfMat->Gk[224] = 1.0;
	
	/*量测噪声矩阵*/
	TA_kfMat->Rk[0] = TA_kfMat->Pxx_Diag_Ini[3];
	TA_kfMat->Rk[5] = TA_kfMat->Pxx_Diag_Ini[4];
	TA_kfMat->Rk[10] = TA_kfMat->Pxx_Diag_Ini[5];
	TA_kfMat->Rk[15] = TA_kfMat->Pxx_Diag_Ini[2];

	TA_kfMat->Rk[0]  = 0.01;
	TA_kfMat->Rk[5]  = 0.01;
	TA_kfMat->Rk[10] = 0.01;
	TA_kfMat->Rk[15] = 8.46159499407524e-08;

	/*系统噪声矩阵*/
	TA_kfMat->Qk[0]  = 4.23079749703762e-12;
	TA_kfMat->Qk[16] = 4.23079749703762e-12;
	TA_kfMat->Qk[32] = 4.23079749703762e-12;
	TA_kfMat->Qk[48] = 4.78273958776818e-09;
	TA_kfMat->Qk[64] = 4.78273958776818e-09;
	TA_kfMat->Qk[80] = 4.78273958776818e-09;

	/*方差矩阵*/
	TA_kfMat->Pxx[0]   = TA_kfMat->Pxx_Diag_Ini[0];
	TA_kfMat->Pxx[16]  = TA_kfMat->Pxx_Diag_Ini[1];
	TA_kfMat->Pxx[32]  = TA_kfMat->Pxx_Diag_Ini[2];
	TA_kfMat->Pxx[48]  = TA_kfMat->Pxx_Diag_Ini[3];
	TA_kfMat->Pxx[64]  = TA_kfMat->Pxx_Diag_Ini[4];
	TA_kfMat->Pxx[80]  = TA_kfMat->Pxx_Diag_Ini[5];
	TA_kfMat->Pxx[96]  = TA_kfMat->Pxx_Diag_Ini[6];
	TA_kfMat->Pxx[112] = TA_kfMat->Pxx_Diag_Ini[7];
	TA_kfMat->Pxx[128] = TA_kfMat->Pxx_Diag_Ini[8];
	TA_kfMat->Pxx[144] = TA_kfMat->Pxx_Diag_Ini[9];
	TA_kfMat->Pxx[160] = TA_kfMat->Pxx_Diag_Ini[10];
	TA_kfMat->Pxx[176] = TA_kfMat->Pxx_Diag_Ini[11];
	TA_kfMat->Pxx[192] = TA_kfMat->Pxx_Diag_Ini[12];
	TA_kfMat->Pxx[208] = TA_kfMat->Pxx_Diag_Ini[13];
	TA_kfMat->Pxx[224] = TA_kfMat->Pxx_Diag_Ini[14];

	/*方差下限*/
	TA_kfMat->Pxx_min[0]  = 1.0e-40;
	TA_kfMat->Pxx_min[1]  = 1.0e-40;
	TA_kfMat->Pxx_min[2]  = 1.0e-40;
	TA_kfMat->Pxx_min[3]  = 1.0e-40;
	TA_kfMat->Pxx_min[4]  = 1.0e-40;
	TA_kfMat->Pxx_min[5]  = 1.0e-40;
	TA_kfMat->Pxx_min[6]  = 1.0e-40;
	TA_kfMat->Pxx_min[7]  = 1.0e-40;
	TA_kfMat->Pxx_min[8]  = 1.0e-40;
	TA_kfMat->Pxx_min[9]  = 1.0e-40;
	TA_kfMat->Pxx_min[10] = 1.0e-40;
	TA_kfMat->Pxx_min[11] = 1.0e-40;
	TA_kfMat->Pxx_min[12] = 1.0e-40;
	TA_kfMat->Pxx_min[13] = 1.0e-40;
	TA_kfMat->Pxx_min[14] = 1.0e-40;

	/*方差上限*/
	Matrix_MulConst(NAVI_KF_DX, 1, TA_kfMat->Pxx_Diag_Ini, NAVI_SCALE_PxxLIM, TA_kfMat->Pxx_max);
}

void trans_align_kf_matrix(KALMANFILTER_TRANSFER_ALIG* TA_kfMat_matrix, SINS_DATA* SINSdata_TA_matrix, MASTER_DATA* Master_Data)
{
	
	double ft[TA_DX][TA_DX] = { 0.0 };
	unsigned char i = 0, j = 0;
	
	/*状态矩阵*/
	memset(ft, 0, sizeof(ft));
	ft[0][0] = 0.0;                              ft[0][1] = TA_kfMat_matrix->wnin_master[2];  ft[0][2] = -TA_kfMat_matrix->wnin_master[1];
	ft[1][0] = -TA_kfMat_matrix->wnin_master[2]; ft[1][1] = 0.0;                              ft[1][2] = TA_kfMat_matrix->wnin_master[0];
	ft[2][0] = TA_kfMat_matrix->wnin_master[1];  ft[2][1] = -TA_kfMat_matrix->wnin_master[0]; ft[2][2] = 0.0;

	ft[3][0] = 0.0;                              ft[3][1] = -SINSdata_TA_matrix->sfn[2];      ft[3][2] = SINSdata_TA_matrix->sfn[1];
	ft[4][0] = SINSdata_TA_matrix->sfn[2];       ft[4][1] = 0.0;                              ft[4][2] = -SINSdata_TA_matrix->sfn[0];
	ft[5][0] = -SINSdata_TA_matrix->sfn[1];      ft[5][1] = SINSdata_TA_matrix->sfn[0];       ft[5][2] = 0.0;
											     										      
	ft[0][6] = -SINSdata_TA_matrix->Cnb[0];      ft[0][7] = -SINSdata_TA_matrix->Cnb[1];      ft[0][8] = -SINSdata_TA_matrix->Cnb[2];
	ft[1][6] = -SINSdata_TA_matrix->Cnb[3];      ft[1][7] = -SINSdata_TA_matrix->Cnb[4];      ft[1][8] = -SINSdata_TA_matrix->Cnb[5];
	ft[2][6] = -SINSdata_TA_matrix->Cnb[6];      ft[2][7] = -SINSdata_TA_matrix->Cnb[7];      ft[2][8] = -SINSdata_TA_matrix->Cnb[8];
																						      
	ft[3][9] = SINSdata_TA_matrix->Cnb[0];       ft[3][10] = SINSdata_TA_matrix->Cnb[1];      ft[3][11] = SINSdata_TA_matrix->Cnb[2];
	ft[4][9] = SINSdata_TA_matrix->Cnb[3];       ft[4][10] = SINSdata_TA_matrix->Cnb[4];      ft[4][11] = SINSdata_TA_matrix->Cnb[5];
	ft[5][9] = SINSdata_TA_matrix->Cnb[6];       ft[5][10] = SINSdata_TA_matrix->Cnb[7];      ft[5][11] = SINSdata_TA_matrix->Cnb[8];
		
	/*Discrete*/
	for (i = 0; i < 15; i++)
	{
		ft[i][0]  = ft[i][0]  * TA_kfMat_matrix->ntstu; ft[i][1]  = ft[i][1]  * TA_kfMat_matrix->ntstu; ft[i][2]  = ft[i][2] * TA_kfMat_matrix->ntstu;
		ft[i][3]  = ft[i][3]  * TA_kfMat_matrix->ntstu; ft[i][4]  = ft[i][4]  * TA_kfMat_matrix->ntstu; ft[i][5]  = ft[i][5] * TA_kfMat_matrix->ntstu;
		ft[i][6]  = ft[i][6]  * TA_kfMat_matrix->ntstu; ft[i][7]  = ft[i][7]  * TA_kfMat_matrix->ntstu; ft[i][8]  = ft[i][8] * TA_kfMat_matrix->ntstu;
		ft[i][9]  = ft[i][9]  * TA_kfMat_matrix->ntstu; ft[i][10] = ft[i][10] * TA_kfMat_matrix->ntstu; ft[i][11] = ft[i][11] * TA_kfMat_matrix->ntstu;
		ft[i][12] = ft[i][12] * TA_kfMat_matrix->ntstu; ft[i][13] = ft[i][13] * TA_kfMat_matrix->ntstu; ft[i][14] = ft[i][14] * TA_kfMat_matrix->ntstu;
		ft[i][i]  = ft[i][i] + 1.0;
	}
	for (i = 0; i < 15; i++)
	{
		for (j = 0; j < 15; j++)
		{
			TA_kfMat_matrix->Ft[i * TA_DX + j] = ft[i][j];
		}
	}
}

void trans_align_Hk(KALMANFILTER_TRANSFER_ALIG* TA_kfMat_Hk, SINS_DATA* SINSdata_TA_Hk, MASTER_DATA* Master_Data_Hk) {
	double sl = 0.0, cl = 0.0, tl = 0.0, sl2 = 0.0, RN = 0.0, RNh = 0.0, RMh = 0.0;
	double wnie[3] = { 0.0, 0.0, 0.0 }, wnen[3] = { 0.0, 0.0, 0.0 }, wnin[3] = { 0.0, 0.0, 0.0 };
	double qnbs_conj[4] = { 1.0,0.0,0.0,0.0 }, q_tmp[4] = { 1.0,0.0,0.0,0.0 }, rv[3] = { 0.0,0.0,0.0 };
	
	/*主惯导相关信息更新*/
	sl = sin(Master_Data_Hk->lat); cl = cos(Master_Data_Hk->lat); tl = sl / Safe_Den(cl);
	sl2 = sl * sl;
	RN = NAVI_GLVRE / Safe_Den(Safe_sqrt(1.0 - NAVI_GLVE2 * sl2));
	RNh = RN + Master_Data_Hk->alt;
	RMh = RN * (1 - NAVI_GLVE2) / Safe_Den((1 - NAVI_GLVE2 * sl2)) + Master_Data_Hk->alt;
	wnie[0] = 0.0; wnie[1] = NAVI_ETH_WIE * cl; wnie[2] = NAVI_ETH_WIE * sl;
	wnen[0] = -Master_Data_Hk->Venu[1] / Safe_Den(RMh); wnen[1] = Master_Data_Hk->Venu[0] / Safe_Den(RNh); wnen[2] = wnen[1] * tl;
	wnin[0] = wnen[0]; wnin[1] = wnie[1] + wnen[1]; wnin[2] = wnie[2] + wnen[2];
	
	memcpy(TA_kfMat_Hk->wnin_master, wnin, sizeof(wnin));
	memcpy(TA_kfMat_Hk->Att_master, Master_Data_Hk->att_enu2rfu_312, 3 * sizeof(double));
	Diffusion_Att(TA_kfMat_Hk->Att_master, TA_kfMat_Hk->Cnb_master, TA_kfMat_Hk->Cbn_master, TA_kfMat_Hk->Qnb_master);
	
	/*量测计算*/
	TA_kfMat_Hk->Hk[3]  = 1.0;
	TA_kfMat_Hk->Hk[19] = 1.0;
	TA_kfMat_Hk->Hk[35] = 1.0;
	TA_kfMat_Hk->Hk[47] = 1.0;
	TA_kfMat_Hk->Hk[57] = -SINSdata_TA_Hk->Cnb[6];
	TA_kfMat_Hk->Hk[58] = -SINSdata_TA_Hk->Cnb[7];
	TA_kfMat_Hk->Hk[59] = -SINSdata_TA_Hk->Cnb[8];

	/*量测值计算*/
	qnbs_conj[0] =  SINSdata_TA_Hk->Qnb[0];//共轭四元数
	qnbs_conj[1] = -SINSdata_TA_Hk->Qnb[1];
	qnbs_conj[2] = -SINSdata_TA_Hk->Qnb[2];
	qnbs_conj[3] = -SINSdata_TA_Hk->Qnb[3];
	qmul(q_tmp, TA_kfMat_Hk->Qnb_master, qnbs_conj);
	q2rv(rv, q_tmp);
	
	cros(SINSdata_TA_Hk->OmgXYZ, TA_kfMat_Hk->level_arm_master, TA_kfMat_Hk->Vel_b_lever_arm_master);
	Matrix_Mul(3, 3, 1, SINSdata_TA_Hk->Cnb, TA_kfMat_Hk->Vel_b_lever_arm_master, TA_kfMat_Hk->Vel_n_lever_arm_master);
	TA_kfMat_Hk->Zk[0] = SINSdata_TA_Hk->Venu[0] + TA_kfMat_Hk->Vel_n_lever_arm_master[0] - Master_Data_Hk->Venu[0];
	TA_kfMat_Hk->Zk[1] = SINSdata_TA_Hk->Venu[1] + TA_kfMat_Hk->Vel_n_lever_arm_master[1] - Master_Data_Hk->Venu[1];
	TA_kfMat_Hk->Zk[2] = SINSdata_TA_Hk->Venu[2] + TA_kfMat_Hk->Vel_n_lever_arm_master[2] - Master_Data_Hk->Venu[2];
	TA_kfMat_Hk->Zk[3] = rv[2];
	//TA_kfMat_Hk->Zk[3] = TA_kfMat_Hk->Cnb_master[3] * SINSdata_TA_Hk->Cbn[0]
	//	+ TA_kfMat_Hk->Cnb_master[4] * SINSdata_TA_Hk->Cbn[3]
	//	+ TA_kfMat_Hk->Cnb_master[5] * SINSdata_TA_Hk->Cbn[6]; //Cnb_master的第二行 * Cbn_slave的第一列
}

void trans_align_kf_time_update(KALMANFILTER_TRANSFER_ALIG* TA_kfMat_matrix, INTERNAL* s_IntStrct_matrix)
{

}

void trans_align_kf_measurement_update(KALMANFILTER_TRANSFER_ALIG* TA_kfMat_matrix, INTERNAL* s_IntStrct_matrix)
{

}

void navi_kf_Init(KALMANFILTER_NAVI* NaviKfMat)
{
	unsigned char i = 0;
	double pxx_eb = NAVI_MIN_Pxx_EB * 100.0;
	double pxx_db = NAVI_MIN_Pxx_DB * 10000.0;

	/*matrix zero setting*/
	memset(NaviKfMat->Ft, 0, sizeof(NaviKfMat->Ft));
	memset(NaviKfMat->Qk, 0, sizeof(NaviKfMat->Qk));
	memset(NaviKfMat->Gk, 0, sizeof(NaviKfMat->Gk));
	memset(NaviKfMat->Hk, 0, sizeof(NaviKfMat->Hk));
	memset(NaviKfMat->Kk, 0, sizeof(NaviKfMat->Kk));
	memset(NaviKfMat->Pxx, 0, sizeof(NaviKfMat->Pxx));
	memset(NaviKfMat->Rk, 0, sizeof(NaviKfMat->Rk));
	memset(NaviKfMat->Xk, 0, sizeof(NaviKfMat->Xk));
	memset(NaviKfMat->Zk, 0, sizeof(NaviKfMat->Zk));

	NaviKfMat->Pxx_Diag_Ini[0] = NAVI_KF_DA * NAVI_KF_DA;
	NaviKfMat->Pxx_Diag_Ini[1] = NAVI_KF_DA * NAVI_KF_DA;
	NaviKfMat->Pxx_Diag_Ini[2] = NAVI_KF_DA * NAVI_KF_DA;
	NaviKfMat->Pxx_Diag_Ini[3] = NAVI_KF_DV * NAVI_KF_DV;
	NaviKfMat->Pxx_Diag_Ini[4] = NAVI_KF_DV * NAVI_KF_DV;
	NaviKfMat->Pxx_Diag_Ini[5] = NAVI_KF_DV * NAVI_KF_DV;
	NaviKfMat->Pxx_Diag_Ini[6] = NAVI_KF_DP * NAVI_KF_DP / NAVI_GLVR_AVG / NAVI_GLVR_AVG * NAVI_SCALE_LATLON * NAVI_SCALE_LATLON;
	NaviKfMat->Pxx_Diag_Ini[7] = NAVI_KF_DP * NAVI_KF_DP / NAVI_GLVR_AVG / NAVI_GLVR_AVG * NAVI_SCALE_LATLON * NAVI_SCALE_LATLON;
	NaviKfMat->Pxx_Diag_Ini[8] = NAVI_KF_DP * NAVI_KF_DP;
	NaviKfMat->Pxx_Diag_Ini[9] = pxx_eb;
	NaviKfMat->Pxx_Diag_Ini[10] = pxx_eb;
	NaviKfMat->Pxx_Diag_Ini[11] = pxx_eb;
	NaviKfMat->Pxx_Diag_Ini[12] = pxx_db;
	NaviKfMat->Pxx_Diag_Ini[13] = pxx_db;
	NaviKfMat->Pxx_Diag_Ini[14] = pxx_db;

	for (i = 0; i < 3; i++)
	{
		NaviKfMat->Qk[i * NAVI_KF_DX + i] = NAVI_KF_WEB * NAVI_KF_WEB * NaviKfMat->ntstu;
		NaviKfMat->Qk[(i + 3) * NAVI_KF_DX + i + 3] = NAVI_KF_DV * NAVI_KF_DV * NAVI_KF_Rk_to_Qk;
	}

	/**/NaviKfMat->Gk[0] = 1.0; NaviKfMat->Gk[16] = 1.0; NaviKfMat->Gk[32] = 1.0; NaviKfMat->Gk[48] = 1.0; NaviKfMat->Gk[64] = 1.0;
	NaviKfMat->Gk[80] = 1.0; NaviKfMat->Gk[96] = 1.0; NaviKfMat->Gk[112] = 1.0; NaviKfMat->Gk[128] = 1.0; NaviKfMat->Gk[144] = 1.0;
	NaviKfMat->Gk[160] = 1.0; NaviKfMat->Gk[176] = 1.0; NaviKfMat->Gk[192] = 1.0; NaviKfMat->Gk[208] = 1.0; NaviKfMat->Gk[224] = 1.0;
#ifdef ONLY_POS
	NaviKfMat->Rk[0] = NaviKfMat->Pxx_Diag_Ini[6];
	NaviKfMat->Rk[4] = NaviKfMat->Pxx_Diag_Ini[7];
	NaviKfMat->Rk[8] = NaviKfMat->Pxx_Diag_Ini[8];
#endif
#ifdef ONLY_VEL
	NaviKfMat->Rk[0] = NaviKfMat->Pxx_Diag_Ini[3];
	NaviKfMat->Rk[4] = NaviKfMat->Pxx_Diag_Ini[4];
	NaviKfMat->Rk[8] = NaviKfMat->Pxx_Diag_Ini[5];
#endif
#ifdef VEL_AND_POS
	NaviKfMat->Rk[0] = NaviKfMat->Pxx_Diag_Ini[3];
	NaviKfMat->Rk[7] = NaviKfMat->Pxx_Diag_Ini[4];
	NaviKfMat->Rk[14] = NaviKfMat->Pxx_Diag_Ini[5];
	NaviKfMat->Rk[21] = NaviKfMat->Pxx_Diag_Ini[6];
	NaviKfMat->Rk[28] = NaviKfMat->Pxx_Diag_Ini[7];
	NaviKfMat->Rk[35] = NaviKfMat->Pxx_Diag_Ini[8];
#endif
	NaviKfMat->Pxx[0] = NaviKfMat->Pxx_Diag_Ini[0] * 10.0;
	NaviKfMat->Pxx[16] = NaviKfMat->Pxx_Diag_Ini[1] * 10.0;
	NaviKfMat->Pxx[32] = NaviKfMat->Pxx_Diag_Ini[2] * 10.0;
	NaviKfMat->Pxx[48] = NaviKfMat->Pxx_Diag_Ini[3];
	NaviKfMat->Pxx[64] = NaviKfMat->Pxx_Diag_Ini[4];
	NaviKfMat->Pxx[80] = NaviKfMat->Pxx_Diag_Ini[5];
	NaviKfMat->Pxx[96] = NaviKfMat->Pxx_Diag_Ini[6];
	NaviKfMat->Pxx[112] = NaviKfMat->Pxx_Diag_Ini[7];
	NaviKfMat->Pxx[128] = NaviKfMat->Pxx_Diag_Ini[8];
	NaviKfMat->Pxx[144] = NaviKfMat->Pxx_Diag_Ini[9];
	NaviKfMat->Pxx[160] = NaviKfMat->Pxx_Diag_Ini[10];
	NaviKfMat->Pxx[176] = NaviKfMat->Pxx_Diag_Ini[11];
	NaviKfMat->Pxx[192] = NaviKfMat->Pxx_Diag_Ini[12];
	NaviKfMat->Pxx[208] = NaviKfMat->Pxx_Diag_Ini[13];
	NaviKfMat->Pxx[224] = NaviKfMat->Pxx_Diag_Ini[14];
	memcpy(NaviKfMat->Pxx_latest, NaviKfMat->Pxx, sizeof(NaviKfMat->Pxx_latest));

	/*方差下限*/
	memset(NaviKfMat->Pxx_min, 0, sizeof(NaviKfMat->Pxx_min));
	NaviKfMat->Pxx_min[0] = NAVI_MIN_Pxx_Att;
	NaviKfMat->Pxx_min[1] = NAVI_MIN_Pxx_Att;
	NaviKfMat->Pxx_min[2] = NAVI_MIN_Pxx_Att;
	NaviKfMat->Pxx_min[3] = NAVI_MIN_Pxx_Vel;
	NaviKfMat->Pxx_min[4] = NAVI_MIN_Pxx_Vel;
	NaviKfMat->Pxx_min[5] = NAVI_MIN_Pxx_Vel;
	NaviKfMat->Pxx_min[6] = NAVI_MIN_Pxx_Pos;
	NaviKfMat->Pxx_min[7] = NAVI_MIN_Pxx_Pos;
	NaviKfMat->Pxx_min[8] = NAVI_MIN_Pxx_Pos;
	NaviKfMat->Pxx_min[9] = NAVI_MIN_Pxx_EB;
	NaviKfMat->Pxx_min[10] = NAVI_MIN_Pxx_EB;
	NaviKfMat->Pxx_min[11] = NAVI_MIN_Pxx_EB;
	NaviKfMat->Pxx_min[12] = NAVI_MIN_Pxx_DB;
	NaviKfMat->Pxx_min[13] = NAVI_MIN_Pxx_DB;
	NaviKfMat->Pxx_min[14] = NAVI_MIN_Pxx_DB;
	/*方差上限*/
	Matrix_MulConst(NAVI_KF_DX, 1, NaviKfMat->Pxx_Diag_Ini, NAVI_SCALE_PxxLIM, NaviKfMat->Pxx_max);

#ifdef ONLY_POS
	NaviKfMat->Hk[6] = 1.0;
	NaviKfMat->Hk[22] = 1.0;
	NaviKfMat->Hk[38] = 1.0;
#endif
#ifdef ONLY_VEL
	NaviKfMat->Hk[3] = 1.0;
	NaviKfMat->Hk[19] = 1.0;
	NaviKfMat->Hk[35] = 1.0;
#endif
#ifdef VEL_AND_POS
	NaviKfMat->Hk[3] = 1.0;
	NaviKfMat->Hk[19] = 1.0;
	NaviKfMat->Hk[35] = 1.0;
	NaviKfMat->Hk[51] = 1.0;
	NaviKfMat->Hk[67] = 1.0;
	NaviKfMat->Hk[83] = 1.0;
#endif
}

void navi_kf_Pxx_Init_dynamic(KALMANFILTER_NAVI* NaviKfMat)
{
	double tmp_phi[3] = { 0.0,0.0,0.0 };
	double tmp_eb[3] = { 0.0,0.0,0.0 };
	double tmp_db[3] = { 0.0,0.0,0.0 };
	tmp_phi[0] = NaviKfMat->Pxx[0];
	tmp_phi[1] = NaviKfMat->Pxx[16];
	tmp_phi[2] = NaviKfMat->Pxx[32];
	tmp_eb[0] = NaviKfMat->Pxx[144];
	tmp_eb[1] = NaviKfMat->Pxx[160];
	tmp_eb[2] = NaviKfMat->Pxx[176];
	tmp_db[0] = NaviKfMat->Pxx[192];
	tmp_db[1] = NaviKfMat->Pxx[208];
	tmp_db[2] = NaviKfMat->Pxx[224];
	memset(NaviKfMat->Pxx, 0, sizeof(NaviKfMat->Pxx));
	/*姿态方差保持*/
	NaviKfMat->Pxx[0] = tmp_phi[0];
	NaviKfMat->Pxx[16] = tmp_phi[1];
	NaviKfMat->Pxx[32] = tmp_phi[2];
	/*速度位置方差重置*/
	NaviKfMat->Pxx[48] = NaviKfMat->Pxx_Diag_Ini[3];
	NaviKfMat->Pxx[64] = NaviKfMat->Pxx_Diag_Ini[4];
	NaviKfMat->Pxx[80] = NaviKfMat->Pxx_Diag_Ini[5];
	NaviKfMat->Pxx[96] = NaviKfMat->Pxx_Diag_Ini[6];
	NaviKfMat->Pxx[112] = NaviKfMat->Pxx_Diag_Ini[7];
	NaviKfMat->Pxx[128] = NaviKfMat->Pxx_Diag_Ini[8];
	/*陀螺及加表零偏方差保持*/
	NaviKfMat->Pxx[144] = tmp_eb[0];
	NaviKfMat->Pxx[160] = tmp_eb[1];
	NaviKfMat->Pxx[176] = tmp_eb[2];
	NaviKfMat->Pxx[192] = tmp_db[0];
	NaviKfMat->Pxx[208] = tmp_db[1];
	NaviKfMat->Pxx[224] = tmp_db[2];
}

void NaviKf_Matrix(KALMANFILTER_NAVI* Kf, SINS_DATA* Sins, EARTH* Eth)
{
	unsigned char i = 0, j = 0;
	double secl = 0.0, f_RMh = 0.0, f_RNh = 0.0, f_clRNh = 0.0, f_RMh2 = 0.0, f_RNh2 = 0.0,
		vE_RNh2 = 0.0, scl = 0.0, vE_clRNh = 0.0, vN_RMh2 = 0.0, mp1[9], mp2[9], avn[9],
		awn[9], mav[9], map[9], mvv[9], mvp[9], mpap[9], mpp[9], ft[15][15];

	/*zeros setting*/
	memset(mp1, 0, sizeof(mp1)); memset(mp2, 0, sizeof(mp2)); memset(avn, 0, sizeof(avn));
	memset(awn, 0, sizeof(awn)); memset(mav, 0, sizeof(mav)); memset(map, 0, sizeof(map));
	memset(mvv, 0, sizeof(mvv)); memset(mpap, 0, sizeof(mpap)); memset(mpp, 0, sizeof(mpp));
	memset(mvp, 0, sizeof(mvp)); memset(ft, 0, sizeof(ft));

	secl = 1.0 / Eth->cl; f_RMh = 1.0 / Eth->RMh; f_RNh = 1.0 / Eth->RNh;
	f_clRNh = 1.0 / Eth->clRNh; f_RMh2 = f_RMh * f_RMh; f_RNh2 = f_RNh * f_RNh;
	vE_clRNh = Sins->Venu[0] * f_clRNh; vE_RNh2 = Sins->Venu[0] * f_RNh2;
	vN_RMh2 = Sins->Venu[1] * f_RMh2;
	mp1[1] = -Eth->wnie[2]; mp1[2] = Eth->wnie[1]; mp2[2] = vE_clRNh * secl;
	mp2[6] = vN_RMh2; mp2[7] = -vE_RNh2; mp2[8] = -vE_RNh2 * Eth->tl;
	avn[1] = Sins->Venu[2]; avn[2] = -Sins->Venu[1]; avn[3] = -Sins->Venu[2];
	avn[5] = Sins->Venu[0]; avn[6] = Sins->Venu[1]; avn[7] = -Sins->Venu[0];
	awn[1] = Eth->wnien[2]; awn[2] = -Eth->wnien[1]; awn[3] = -Eth->wnien[2];
	awn[5] = Eth->wnien[0]; awn[6] = Eth->wnien[1]; awn[7] = -Eth->wnien[0];
	mav[1] = f_RNh; mav[2] = f_RNh * Eth->tl; mav[3] = -f_RMh;
	Matrix_Mul_333(mav, avn, mvv);
	for (i = 0; i < 9; i++)
	{
		map[i] = mp1[i] + mp2[i];
		mvv[i] = mvv[i] - awn[i];
		mpap[i] = mp1[i] + map[i];
	}
	Matrix_Mul_333(mpap, avn, mvp);
	scl = Eth->sl * Eth->cl;
	mvp[2] = mvp[2] - NAVI_G0 * (5.27094e-3 * 2.0 * scl + 2.32718e-5 * 4.0 * Eth->sl2 * scl);
	mvp[8] = mvp[8] + 3.086e-6;
	mpp[1] = vE_clRNh * Eth->tl;
	mpp[6] = -vN_RMh2;
	mpp[7] = -vE_RNh2 * secl;
	/*Maa*/
	ft[0][0] = 0;			  ft[0][1] = Eth->wnin[2];    ft[0][2] = -Eth->wnin[1];
	ft[1][0] = -Eth->wnin[2]; ft[1][1] = 0;               ft[1][2] = Eth->wnin[0];
	ft[2][0] = Eth->wnin[1];  ft[2][1] = -Eth->wnin[0];   ft[2][2] = 0;
	/*Mav*/
	ft[0][3] = mav[0]; ft[0][4] = mav[3]; ft[0][5] = mav[6];
	ft[1][3] = mav[1]; ft[1][4] = mav[4]; ft[1][5] = mav[7];
	ft[2][3] = mav[2]; ft[2][4] = mav[5]; ft[2][5] = mav[8];
	/*Map*/
	ft[0][6] = map[0] / NAVI_SCALE_LATLON; ft[0][7] = map[3] / NAVI_SCALE_LATLON; ft[0][8] = map[6];
	ft[1][6] = map[1] / NAVI_SCALE_LATLON; ft[1][7] = map[4] / NAVI_SCALE_LATLON; ft[1][8] = map[7];
	ft[2][6] = map[2] / NAVI_SCALE_LATLON; ft[2][7] = map[5] / NAVI_SCALE_LATLON; ft[2][8] = map[8];
	/*Cnb*/
	ft[0][9] = -Sins->Cnb[0]; ft[0][10] = -Sins->Cnb[1]; ft[0][11] = -Sins->Cnb[2];
	ft[1][9] = -Sins->Cnb[3]; ft[1][10] = -Sins->Cnb[4]; ft[1][11] = -Sins->Cnb[5];
	ft[2][9] = -Sins->Cnb[6]; ft[2][10] = -Sins->Cnb[7]; ft[2][11] = -Sins->Cnb[8];
	/*Mva*/
	ft[3][0] = 0;			  ft[3][1] = -Sins->sfn[2]; ft[3][2] = Sins->sfn[1];
	ft[4][0] = Sins->sfn[2];  ft[4][1] = 0;				ft[4][2] = -Sins->sfn[0];
	ft[5][0] = -Sins->sfn[1]; ft[5][1] = Sins->sfn[0];  ft[5][2] = 0;
	/*Mvv*/
	ft[3][3] = mvv[0]; ft[3][4] = mvv[3]; ft[3][5] = mvv[6];
	ft[4][3] = mvv[1]; ft[4][4] = mvv[4]; ft[4][5] = mvv[7];
	ft[5][3] = mvv[2]; ft[5][4] = mvv[5]; ft[5][5] = mvv[8];
	/*Mvp*/
	ft[3][6] = mvp[0] / NAVI_SCALE_LATLON; ft[3][7] = mvp[3] / NAVI_SCALE_LATLON; ft[3][8] = mvp[6];
	ft[4][6] = mvp[1] / NAVI_SCALE_LATLON; ft[4][7] = mvp[4] / NAVI_SCALE_LATLON; ft[4][8] = mvp[7];
	ft[5][6] = mvp[2] / NAVI_SCALE_LATLON; ft[5][7] = mvp[5] / NAVI_SCALE_LATLON; ft[5][8] = mvp[8];
	/*Cnb*/
	ft[3][12] = Sins->Cnb[0]; ft[3][13] = Sins->Cnb[1]; ft[3][14] = Sins->Cnb[2];
	ft[4][12] = Sins->Cnb[3]; ft[4][13] = Sins->Cnb[4]; ft[4][14] = Sins->Cnb[5];
	ft[5][12] = Sins->Cnb[6]; ft[5][13] = Sins->Cnb[7]; ft[5][14] = Sins->Cnb[8];
	/*Mpv*/
	ft[6][3] = 0;                              ft[6][4] = NAVI_SCALE_LATLON / Eth->clRNh; ft[6][5] = 0;
	ft[7][3] = NAVI_SCALE_LATLON / Eth->clRNh; ft[7][4] = 0;                              ft[7][5] = 0;
	ft[8][3] = 0;                              ft[8][4] = 0;                              ft[8][5] = 1.0;
	/*Mpp*/
	ft[6][6] = mpp[0];                     ft[6][7] = mpp[3];                     ft[6][8] = mpp[6] * NAVI_SCALE_LATLON;
	ft[7][6] = mpp[1];                     ft[7][7] = mpp[4];                     ft[7][8] = mpp[7] * NAVI_SCALE_LATLON;
	ft[8][6] = mpp[2] / NAVI_SCALE_LATLON; ft[8][7] = mpp[5] / NAVI_SCALE_LATLON; ft[8][8] = mpp[8];

	/*Discrete*/
	for (i = 0; i < 15; i++)
	{
		ft[i][0] = ft[i][0] * Kf->ntstu; ft[i][1] = ft[i][1] * Kf->ntstu; ft[i][2] = ft[i][2] * Kf->ntstu;
		ft[i][3] = ft[i][3] * Kf->ntstu; ft[i][4] = ft[i][4] * Kf->ntstu; ft[i][5] = ft[i][5] * Kf->ntstu;
		ft[i][6] = ft[i][6] * Kf->ntstu; ft[i][7] = ft[i][7] * Kf->ntstu; ft[i][8] = ft[i][8] * Kf->ntstu;
		ft[i][9] = ft[i][9] * Kf->ntstu; ft[i][10] = ft[i][10] * Kf->ntstu; ft[i][11] = ft[i][11] * Kf->ntstu;
		ft[i][12] = ft[i][12] * Kf->ntstu; ft[i][13] = ft[i][13] * Kf->ntstu; ft[i][14] = ft[i][14] * Kf->ntstu;
		ft[i][i] = ft[i][i] + 1.0;
	}
	for (i = 0; i < 15; i++)
	{
		for (j = 0; j < 15; j++)
		{
			Kf->Ft[i * NAVI_KF_DX + j] = ft[i][j];
		}
	}
}

void Kf_timeupdate(double* Ft, double* X, double* Pxx, double* Gk, double* Qk, unsigned char Dx, unsigned char Dz)
{
	// 1. 状态预测 X = Ft * X
	memset(KFt_X_tmp, 0, sizeof(KFt_X_tmp));
	Matrix_Mul(Dx, Dx, 1, Ft, X, KFt_X_tmp);
	memcpy(X, KFt_X_tmp, Dx * sizeof(double));
	memset(KFt_X_tmp, 0, sizeof(KFt_X_tmp));

	// 2. 协方差预测 Pxx = Ft*Pxx*Ft' + Gk*Qk*Gk'
	memset(KFt_M_temp1, 0, sizeof(KFt_M_temp1));
	memset(KFt_M_temp2, 0, sizeof(KFt_M_temp2));
	Matrix_ABAT(Dx, Dx, Ft, Pxx, KFt_M_temp1);
	Matrix_ABAT(Dx, Dx, Gk, Qk, KFt_M_temp2);
	Matrix_Add(Dx, Dx, KFt_M_temp1, KFt_M_temp2, Pxx);
	memset(KFt_M_temp1, 0, sizeof(KFt_M_temp1));
	memset(KFt_M_temp2, 0, sizeof(KFt_M_temp2));

}

bool_t Kf_measupdate(double* X, double* Pxx, double* Rk, double* H, double* Kk, double* Zk, unsigned char Dx, unsigned char Dz)
{
	unsigned char IsInv = 0, i = 0, j = 0;
	memset(KFm_M_temp1, 0, sizeof(KFm_M_temp1));
	memset(KFm_M_temp2, 0, sizeof(KFm_M_temp2));
	memset(KFm_M_temp3, 0, sizeof(KFm_M_temp3));
	memset(KFm_M_temp4, 0, sizeof(KFm_M_temp4));

	// 1. 计算 S = H*Pxx*H' + Rk
	Matrix_ABAT(Dz, Dx, H, Pxx, KFm_M_temp1);
	Matrix_Add(Dz, Dz, KFm_M_temp1, Rk, KFm_M_temp2);
	memset(KFm_M_temp1, 0, sizeof(KFm_M_temp1));
	memcpy(KFm_M_temp4, KFm_M_temp2, Dz * Dz * sizeof(double));

	// 2. S求逆，容错：不可逆直接返回
	IsInv = Matrix_Inv(KFm_M_temp2, Dz);
	if (0 == IsInv)
	{
		return 0;
	}
	else
	{
		// 3. 计算卡尔曼增益 Kk = Pxx*H'*inv(S)
		Matrix_Trans(Dz, Dx, H, KFm_M_temp1);
		Matrix_Mul(Dx, Dx, Dz, Pxx, KFm_M_temp1, KFm_M_temp3);
		Matrix_Mul(Dx, Dz, Dz, KFm_M_temp3, KFm_M_temp2, Kk);
		memset(KFm_M_temp1, 0, sizeof(KFm_M_temp1));
		memset(KFm_M_temp2, 0, sizeof(KFm_M_temp2));
		memset(KFm_M_temp3, 0, sizeof(KFm_M_temp3));

		// 4. 状态更新 X = X + Kk*(Zk - H*X)
		Matrix_Mul(Dz, Dx, 1, H, X, KFm_M_temp2);
		Matrix_Sub(Dz, 1, Zk, KFm_M_temp2, KFm_M_temp1);
		memset(KFm_M_temp2, 0, sizeof(KFm_M_temp2));
		Matrix_Mul(Dx, Dz, 1, Kk, KFm_M_temp1, KFm_M_temp2);
		Matrix_Add(Dx, 1, X, KFm_M_temp2, KFm_M_temp3);
		memcpy(X, KFm_M_temp3, Dx * sizeof(double));
		memset(KFm_M_temp1, 0, sizeof(KFm_M_temp1));
		memset(KFm_M_temp2, 0, sizeof(KFm_M_temp2));
		memset(KFm_M_temp3, 0, sizeof(KFm_M_temp3));

		// 5. 协方差更新 Pxx = 0.5 * (Pxx - Kk*S*Kk' + (Pxx - Kk*S*Kk')')
		Matrix_ABAT(Dx, Dz, Kk, KFm_M_temp4, KFm_M_temp1);
		memset(KFm_M_temp4, 0, sizeof(KFm_M_temp4));
		Matrix_Sub(Dx, Dx, Pxx, KFm_M_temp1, KFm_M_temp4);
		memset(KFm_M_temp1, 0, sizeof(KFm_M_temp1));
		Matrix_Trans(Dx, Dx, KFm_M_temp4, KFm_M_temp1);
		for (i = 0; i < Dx; i++)
		{
			for (j = 0; j < Dx; j++)
			{
				Pxx[i * Dx + j] = (KFm_M_temp4[i * Dx + j] + KFm_M_temp1[i * Dx + j]) * 0.5;
			}
		}
		return 1;
	}
}

void navigation_output(INTERNAL* s_IntStrct_Out, NAVI_INPUT* s_Nain_In, NAVI_OUTPUT* s_Naout_Out)
{
	double tmp[3] = { 0.0,0.0,0.0 };
	s_Naout_Out->Counter_sins = s_IntStrct_Out->SINSdata.Num_SINS;
	s_Naout_Out->Counter_kal = s_IntStrct_Out->NaviKfMat.Kalman_total_Cnt;

	/*理论射向刷新后，重新计算发射系相关参数*/
	if (s_Nain_In->G_sys_permission)
	{
		s_Nain_In->G_sys_permission = 0;
		s_Naout_Out->Avp_e.Cege_flg = 0;
	}

	Diffusion_avp(&s_Naout_Out->Avp_n, &s_Naout_Out->Avp_g, &s_Naout_Out->Avp_a, &s_Naout_Out->Avp_e,
		&s_IntStrct_Out->eth, &s_Naout_Out->Att, &s_IntStrct_Out->SINSdata,
		s_Nain_In->Origin_Gsys_BLHA[0], s_Nain_In->Origin_Gsys_BLHA[1], s_Nain_In->Origin_Gsys_BLHA[2], s_Nain_In->Origin_Gsys_BLHA[3],
		(double)s_IntStrct_Out->SINSdata.Num_SINS * s_IntStrct_Out->SINSdata.nts);
	/**/
	Matrix_Mul_331(s_Naout_Out->Avp_g.Cgn, s_IntStrct_Out->SINSdata.Acc_n, s_Naout_Out->NavitoFlyCtrl.Acc_G);
	s_Naout_Out->NavitoFlyCtrl.Angle_A_PYR[0] = s_Naout_Out->Att.AtoFUR_321[0];
	s_Naout_Out->NavitoFlyCtrl.Angle_A_PYR[1] = s_Naout_Out->Att.AtoFUR_321[2];
	s_Naout_Out->NavitoFlyCtrl.Angle_A_PYR[2] = s_Naout_Out->Att.AtoFUR_321[1];
	s_Naout_Out->NavitoFlyCtrl.Angle_G_PYR[0] = s_Naout_Out->Att.GtoFUR_321[0];
	s_Naout_Out->NavitoFlyCtrl.Angle_G_PYR[1] = s_Naout_Out->Att.GtoFUR_321[2];
	s_Naout_Out->NavitoFlyCtrl.Angle_G_PYR[2] = s_Naout_Out->Att.GtoFUR_321[1];
	s_Naout_Out->NavitoFlyCtrl.Angle_A_PYR_fix[0] = s_Naout_Out->Att.AtoFUR_321_fix[0];
	s_Naout_Out->NavitoFlyCtrl.Angle_A_PYR_fix[1] = s_Naout_Out->Att.AtoFUR_321_fix[2];
	s_Naout_Out->NavitoFlyCtrl.Angle_A_PYR_fix[2] = s_Naout_Out->Att.AtoFUR_321_fix[1];
	memcpy(s_Naout_Out->NavitoFlyCtrl.AtoB, s_Naout_Out->Att.C_AtoFUR, 9 * sizeof(double));
	memcpy(s_Naout_Out->NavitoFlyCtrl.BLH, s_Naout_Out->Avp_n.Pos, 3 * sizeof(double));
	memcpy(s_Naout_Out->NavitoFlyCtrl.EarthRxyz_Init, s_IntStrct_Out->eth.ecdis_XYZ, 3 * sizeof(double));
	s_Naout_Out->NavitoFlyCtrl.EarthRxyz_Init[3] = s_IntStrct_Out->eth.ecdis;
	memcpy(s_Naout_Out->NavitoFlyCtrl.EtoG, s_Naout_Out->Avp_e.Cge, 9 * sizeof(double));
	s_IntStrct_Out->SINSdata.Gravity_n[0] = s_IntStrct_Out->eth.Gravity_n[0];
	s_IntStrct_Out->SINSdata.Gravity_n[1] = s_IntStrct_Out->eth.Gravity_n[1];
	s_IntStrct_Out->SINSdata.Gravity_n[2] = s_IntStrct_Out->eth.Gravity_n[2];
	Matrix_Mul_331(s_Naout_Out->Avp_a.Can, s_IntStrct_Out->SINSdata.Gravity_n, s_Naout_Out->NavitoFlyCtrl.Gravity_A);
	memcpy(s_Naout_Out->NavitoFlyCtrl.GtoA, s_Naout_Out->Avp_a.Cag, 9 * sizeof(double));
	Matrix_MulConst(3, 1, s_IntStrct_Out->SINSdata.AccXYZ, 1.0 / 9.80665, s_Naout_Out->NavitoFlyCtrl.N_B_XYZ);
	tmp[0] = s_Naout_Out->NavitoFlyCtrl.N_B_XYZ[1]; tmp[1] = s_Naout_Out->NavitoFlyCtrl.N_B_XYZ[2]; tmp[2] = s_Naout_Out->NavitoFlyCtrl.N_B_XYZ[0];
	memcpy(s_Naout_Out->NavitoFlyCtrl.N_B_XYZ, tmp, 3 * sizeof(double));
	memcpy(s_Naout_Out->NavitoFlyCtrl.Omg_A_XYZ, s_Nain_In->Imu.OmgXYZ, 3 * sizeof(double));
	memcpy(s_Naout_Out->NavitoFlyCtrl.Pos_G_XYZ, s_Naout_Out->Avp_g.Pos, 3 * sizeof(double));
	s_Naout_Out->NavitoFlyCtrl.Sc = Cal_Range(s_Naout_Out->Avp_g.Pos, s_IntStrct_Out->eth.ecdis_XYZ);
	Matrix_Sub(3, 1, s_Naout_Out->Avp_a.Vel, s_IntStrct_Out->eth.Cnvctd_Vel, s_Naout_Out->NavitoFlyCtrl.Veltd_A);
	Matrix_Mul(3, 3, 1, s_Naout_Out->Avp_n.Cbn, s_Naout_Out->Avp_n.Vel, s_Naout_Out->NavitoFlyCtrl.Vel_B_XYZ);
	tmp[0] = s_Naout_Out->NavitoFlyCtrl.Vel_B_XYZ[1]; tmp[1] = s_Naout_Out->NavitoFlyCtrl.Vel_B_XYZ[2]; tmp[2] = s_Naout_Out->NavitoFlyCtrl.Vel_B_XYZ[0];
	memcpy(s_Naout_Out->NavitoFlyCtrl.Vel_B_XYZ, tmp, 3 * sizeof(double));
	memcpy(s_Naout_Out->NavitoFlyCtrl.Vel_G_XYZ, s_Naout_Out->Avp_g.Vel, 3 * sizeof(double));
	s_Naout_Out->NavitoFlyCtrl.Vel_G = norm3(s_Naout_Out->Avp_g.Vel);
	s_Naout_Out->NavitoFlyCtrl.Vel_U = s_Naout_Out->Avp_n.Vel[2];
	if (s_Nain_In->WdSight_B_flg)
	{
		s_Naout_Out->NavitoFlyCtrl.WdSight_B += s_IntStrct_Out->SINSdata.dAccXYZ[1];
	}
	s_Naout_Out->NavitoFlyCtrl.time_A_sys = s_IntStrct_Out->SINSdata.Num_SINS * s_IntStrct_Out->SINSdata.nts;

	/*行程计算*/
	tmp[0] = s_Naout_Out->Avp_g.Pos[0];
	tmp[1] = s_Naout_Out->Avp_g.Pos[1] - s_Nain_In->Origin_Gsys_BLHA[2];
	tmp[2] = s_Naout_Out->Avp_g.Pos[2];
	s_Naout_Out->NavitoFlyCtrl.xingcheng = norm3(tmp);
}

/*function: double vector to quarters*/
void DoubleVectortoQnb(double vn1[3], double vn2[3], double vb1[3], double vb2[3], double Qnb[4])
{
	int i, j;
	double vntmp1[3] = { 0.0, 0.0, 0.0 }, vntmp2[3] = { 0.0, 0.0, 0.0 }, vbtmp1[3] = { 0.0, 0.0, 0.0 }, vbtmp2[3] = { 0.0, 0.0, 0.0 },
		a[3][3] = { 0.0 }, b[3][3] = { 0.0 }, Cnb[9] = { 0.0 }, norm_vn1 = 0.0, norm_vb1 = 0.0, norm_vntmp1 = 0.0, norm_vbtmp1 = 0.0,
		norm_vntmp2 = 0.0, norm_vbtmp2 = 0.0, norm_Qnb = 0.0;

	/*matrix normalization*/
	cros(vn1, vn2, vntmp1);
	cros(vntmp1, vn1, vntmp2);
	cros(vb1, vb2, vbtmp1);
	cros(vbtmp1, vb1, vbtmp2);
	norm_vn1 = 1.0 / Safe_Den(norm3(vn1)); norm_vb1 = 1.0 / Safe_Den(norm3(vb1));
	norm_vntmp1 = 1.0 / Safe_Den(norm3(vntmp1)); norm_vbtmp1 = 1.0 / Safe_Den(norm3(vbtmp1));
	norm_vntmp2 = 1.0 / Safe_Den(norm3(vntmp2)); norm_vbtmp2 = 1.0 / Safe_Den(norm3(vbtmp2));
	a[0][0] = vn1[0] * norm_vn1; a[0][1] = vntmp1[0] * norm_vntmp1; a[0][2] = vntmp2[0] * norm_vntmp2;
	a[1][0] = vn1[1] * norm_vn1; a[1][1] = vntmp1[1] * norm_vntmp1; a[1][2] = vntmp2[1] * norm_vntmp2;
	a[2][0] = vn1[2] * norm_vn1; a[2][1] = vntmp1[2] * norm_vntmp1; a[2][2] = vntmp2[2] * norm_vntmp2;
	b[0][0] = vb1[0] * norm_vb1; b[0][1] = vbtmp1[0] * norm_vbtmp1; b[0][2] = vbtmp2[0] * norm_vbtmp2;
	b[1][0] = vb1[1] * norm_vb1; b[1][1] = vbtmp1[1] * norm_vbtmp1; b[1][2] = vbtmp2[1] * norm_vbtmp2;
	b[2][0] = vb1[2] * norm_vb1; b[2][1] = vbtmp1[2] * norm_vbtmp1; b[2][2] = vbtmp2[2] * norm_vbtmp2;
	/* a = Cab * b  --->  Cab = a * b' */
	for (i = 0; i < 3; i++)
	{
		for (j = 0; j < 3; j++)
		{
			Cnb[i * 3 + j] = a[i][0] * b[j][0] + a[i][1] * b[j][1] + a[i][2] * b[j][2];
		}
	}
	Trans_Cnb2Qnb(Cnb, Qnb);
	norm_Qnb = 1.0 / Safe_Den(norm4(Qnb));
	Qnb[0] = Qnb[0] * norm_Qnb;
	Qnb[1] = Qnb[1] * norm_Qnb;
	Qnb[2] = Qnb[2] * norm_Qnb;
	Qnb[3] = Qnb[3] * norm_Qnb;
}

/*get ts-matrix from quarters*/
void Diffusion_Cnb(double Cnb[9], double Cbn[9], double Qnb[4], double Att[3])
{
	double c[3][3] = { 0.0 };
	memset(c, 0, sizeof(c));
	Matrix_Trans(3, 3, Cnb, Cbn);
	Trans_Cbn2Att(Cbn, Att, 312);
	Trans_Cnb2Qnb(Cnb, Qnb);
}

/*get ts-matrix from quarters*/
void Diffusion_Cbn(double Cbn[9], double Cnb[9], double Qnb[4], double Att[3])
{
	double c[3][3] = { 0.0 };
	memset(c, 0, sizeof(c));
	Matrix_Trans(3, 3, Cbn, Cnb);
	Trans_Cbn2Att(Cbn, Att, 312);
	Trans_Cnb2Qnb(Cnb, Qnb);
}

/*get quarters from ts-matrix*/
void Diffusion_Qnb(double Qnb[4], double Cnb[9], double Cbn[9], double Att[3])
{
	Cnb[0] = Qnb[0] * Qnb[0] + Qnb[1] * Qnb[1] - Qnb[2] * Qnb[2] - Qnb[3] * Qnb[3];
	Cnb[1] = 2.0 * (Qnb[1] * Qnb[2] - Qnb[0] * Qnb[3]);
	Cnb[2] = 2.0 * (Qnb[1] * Qnb[3] + Qnb[0] * Qnb[2]);
	Cnb[3] = 2.0 * (Qnb[1] * Qnb[2] + Qnb[0] * Qnb[3]);
	Cnb[4] = Qnb[0] * Qnb[0] - Qnb[1] * Qnb[1] + Qnb[2] * Qnb[2] - Qnb[3] * Qnb[3];
	Cnb[5] = 2.0 * (Qnb[2] * Qnb[3] - Qnb[0] * Qnb[1]);
	Cnb[6] = 2.0 * (Qnb[1] * Qnb[3] - Qnb[0] * Qnb[2]);
	Cnb[7] = 2.0 * (Qnb[2] * Qnb[3] + Qnb[0] * Qnb[1]);
	Cnb[8] = Qnb[0] * Qnb[0] - Qnb[1] * Qnb[1] - Qnb[2] * Qnb[2] + Qnb[3] * Qnb[3];
	Matrix_Trans(3, 3, Cnb, Cbn);
	Trans_Cbn2Att(Cbn, Att, 312);
}
/**/
void Diffusion_Att(double Att[3], double Cnb[9], double Cbn[9], double Qnb[4])
{
	double sin_theta = 0.0, sin_gama = 0.0, sin_psi = 0.0, cos_theta = 0.0, cos_gama = 0.0, cos_psi = 0.0;

	/**/
	sin_theta = sin(Att[0]); sin_gama = sin(Att[1]); sin_psi = sin(Att[2]);
	cos_theta = cos(Att[0]); cos_gama = cos(Att[1]); cos_psi = cos(Att[2]);
	Cnb[0] = cos_psi * cos_gama - sin_psi * sin_theta * sin_gama;
	Cnb[1] = -sin_psi * cos_theta;
	Cnb[2] = cos_psi * sin_gama + sin_psi * sin_theta * cos_gama;
	Cnb[3] = sin_psi * cos_gama + cos_psi * sin_theta * sin_gama;
	Cnb[4] = cos_psi * cos_theta;
	Cnb[5] = sin_psi * sin_gama - cos_psi * sin_theta * cos_gama;
	Cnb[6] = -cos_theta * sin_gama;
	Cnb[7] = sin_theta;
	Cnb[8] = cos_theta * cos_gama;
	Matrix_Trans(3, 3, Cnb, Cbn);

	/**/
	sin_theta = sin(Att[0] / 2.0); sin_gama = sin(Att[1] / 2.0); sin_psi = sin(Att[2] / 2.0);
	cos_theta = cos(Att[0] / 2.0); cos_gama = cos(Att[1] / 2.0); cos_psi = cos(Att[2] / 2.0);
	Qnb[0] = cos_theta * cos_gama * cos_psi - sin_theta * sin_gama * sin_psi;
	Qnb[1] = sin_theta * cos_gama * cos_psi - cos_theta * sin_gama * sin_psi;
	Qnb[2] = cos_theta * sin_gama * cos_psi + sin_theta * cos_gama * sin_psi;
	Qnb[3] = cos_theta * cos_gama * sin_psi + sin_theta * sin_gama * cos_psi;
}
void Trans_Cbn2Att(double Cbn[9], double Att[3], unsigned int sequence)
{
	// 定义常量
	const double HALF_PI = 0.5 * NAVI_PI;

	// 根据旋转顺序计算姿态角
	switch (sequence)
	{
	case 312: // ENU to RFU, 3-1-2 顺序
		if (fabs(Cbn[5]) < NAVI_MAX_Cbn)
		{
			Att[0] = Safe_asin(Cbn[5]);                    // theta
			Att[1] = Safe_atan2(-Cbn[2], Cbn[8]);          // gamma
			Att[2] = Safe_atan2(-Cbn[3], Cbn[4]);          // psi
		}
		else
		{
			Att[0] = (Cbn[5] > 0) ? HALF_PI : -HALF_PI;    // theta
			Att[1] = Safe_atan2(Cbn[6], Cbn[0]);           // gamma
			Att[2] = 0.0;                                  // psi
		}
		break;

	case 231: // NUE to FUR, 2-3-1 顺序
		if (fabs(Cbn[1]) < NAVI_MAX_Cbn)
		{
			Att[0] = Safe_asin(Cbn[1]);                   // theta
			Att[1] = Safe_atan2(-Cbn[7], Cbn[4]);         // gamma
			Att[2] = Safe_atan2(-Cbn[2], Cbn[0]);         // psi
		}
		else
		{
			Att[0] = (Cbn[1] > 0) ? HALF_PI : -HALF_PI;   // theta
			Att[1] = Safe_atan2(Cbn[5], Cbn[8]);          // gamma
			Att[2] = 0.0;                                 // psi
		}
		break;

	case 321: // A-sys or G-sys to FUR, 3-2-1 顺序
		if (fabs(Cbn[2]) < NAVI_MAX_Cbn)
		{
			Att[0] = Safe_atan2(Cbn[1], Cbn[0]);         // theta
			Att[1] = Safe_atan2(Cbn[5], Cbn[8]);         // gamma
			Att[2] = -Safe_asin(Cbn[2]);                 // psi
		}
		else
		{
			Att[0] = 0.0;                                // theta
			Att[1] = Safe_atan2(Cbn[3], Cbn[6]);         // gamma
			Att[2] = (Cbn[2] > 0) ? -HALF_PI : HALF_PI;  // psi
		}
		break;

	default:
		// 未知的旋转顺序
		break;
	}
}

void Trans_Cnb2Qnb(double Cnb[9], double Qnb[4])
{
	double tmp_Qnb = { 0.0 };
	if (Cnb[0] >= Cnb[4] + Cnb[8])
	{
		Qnb[1] = 0.5 * Safe_sqrt(1 + Cnb[0] - Cnb[4] - Cnb[8]);
		tmp_Qnb = 1.0 / Safe_Den(4.0 * Qnb[1]);
		Qnb[0] = (Cnb[7] - Cnb[5]) * tmp_Qnb;
		Qnb[2] = (Cnb[1] + Cnb[3]) * tmp_Qnb;
		Qnb[3] = (Cnb[2] + Cnb[6]) * tmp_Qnb;
	}
	else if (Cnb[4] >= Cnb[0] + Cnb[8])
	{
		Qnb[2] = 0.5 * Safe_sqrt(1 - Cnb[0] + Cnb[4] - Cnb[8]);
		tmp_Qnb = 1.0 / Safe_Den(4.0 * Qnb[2]);
		Qnb[0] = (Cnb[2] - Cnb[6]) * tmp_Qnb;
		Qnb[1] = (Cnb[1] + Cnb[3]) * tmp_Qnb;
		Qnb[3] = (Cnb[5] + Cnb[7]) * tmp_Qnb;
	}
	else if (Cnb[8] >= Cnb[0] + Cnb[4])
	{
		Qnb[3] = 0.5 * Safe_sqrt(1 - Cnb[0] - Cnb[4] + Cnb[8]);
		tmp_Qnb = 1.0 / Safe_Den(4.0 * Qnb[3]);
		Qnb[0] = (Cnb[3] - Cnb[1]) * tmp_Qnb;
		Qnb[1] = (Cnb[2] + Cnb[6]) * tmp_Qnb;
		Qnb[2] = (Cnb[5] + Cnb[7]) * tmp_Qnb;
	}
	else
	{
		Qnb[0] = 0.5 * Safe_sqrt(1 + Cnb[0] + Cnb[4] + Cnb[8]);
		tmp_Qnb = 1.0 / Safe_Den(4.0 * Qnb[0]);
		Qnb[1] = (Cnb[7] - Cnb[5]) * tmp_Qnb;
		Qnb[2] = (Cnb[2] - Cnb[6]) * tmp_Qnb;
		Qnb[3] = (Cnb[3] - Cnb[1]) * tmp_Qnb;
	}
}

/*coning& sculling compensation*/
void cnscl(double* Omg, double* Acc, double* phim, double* dvbm)
{
	double wmm[3] = { 0.0 }, vmm[3] = { 0.0 }, rotm[3] = { 0.0 };

	wmm[0] = Omg[0];//角增量
	wmm[1] = Omg[1];
	wmm[2] = Omg[2];

	vmm[0] = Acc[0];//速度增量
	vmm[1] = Acc[1];
	vmm[2] = Acc[2];

	phim[0] = wmm[0];
	phim[1] = wmm[1];
	phim[2] = wmm[2];

	cros(wmm, vmm, rotm);//角增量矢量速度增量
	dvbm[0] = vmm[0] + 0.5 * rotm[0];
	dvbm[1] = vmm[1] + 0.5 * rotm[1];
	dvbm[2] = vmm[2] + 0.5 * rotm[2];
}

void qupdt(double q1[4], double rv[3])
{
	double n2 = { 0.0 }, c = { 0.0 }, s = { 0.0 }, n = { 0.0 }, n_2 = { 0.0 }, q2[4] = { 0.0 }, qnb[4] = { 0.0 }, nq2;
	int i;
	n2 = rv[0] * rv[0] + rv[1] * rv[1] + rv[2] * rv[2];
	if (n2 < 1.0e-8)
	{
		c = 1.0 - n2 * (1.0 / 8.0 - n2 / 384.0);
		s = 1.0 / 2.0 - n2 * (1.0 / 48.0 - n2 / 3840.0);
	}
	else
	{
		n = Safe_sqrt(n2);
		n_2 = n / 2.0;
		c = cos(n_2);
		s = sin(n_2) / Safe_Den(n);
	}
	q2[0] = c;
	q2[1] = s * rv[0];
	q2[2] = s * rv[1];
	q2[3] = s * rv[2];
	qnb[0] = q1[0] * q2[0] - q1[1] * q2[1] - q1[2] * q2[2] - q1[3] * q2[3];
	qnb[1] = q1[0] * q2[1] + q1[1] * q2[0] + q1[2] * q2[3] - q1[3] * q2[2];
	qnb[2] = q1[0] * q2[2] + q1[2] * q2[0] + q1[3] * q2[1] - q1[1] * q2[3];
	qnb[3] = q1[0] * q2[3] + q1[3] * q2[0] + q1[1] * q2[2] - q1[2] * q2[1];
	nq2 = qnb[0] * qnb[0] + qnb[1] * qnb[1] + qnb[2] * qnb[2] + qnb[3] * qnb[3];
	if (nq2 > 1.000001 || nq2 < 0.999999)
	{
		for (i = 0; i < 4; i++)
		{
			qnb[i] = qnb[i] / Safe_Den(Safe_sqrt(nq2));
		}
	}
	for (i = 0; i < 4; i++)
	{
		q1[i] = qnb[i];
	}
}

void qupdt2(double qnb0[4], double wib[3], double wnin[3])
{
	int i;
	double rv_ib0 = 0.0, rv_in0 = 0.0, s = 0.0, n2 = 0.0,
		n = 0.0, n_2 = 0.0, qb1 = 0.0, qb2 = 0.0, qb3 = 0.0,
		qb4 = 0.0, qnb1[4] = { 0.0,0.0,0.0,0.0 }, rv_ib[3] = { 0.0,0.0,0.0 }, rv_in[3] = { 0.0,0.0,0.0 };

	qnb1[0] = 0.0; qnb1[1] = 0.0; qnb1[2] = 0.0; qnb1[3] = 0.0;
	rv_ib[0] = wib[0]; rv_ib[1] = wib[1]; rv_ib[2] = wib[2];
	rv_in[0] = wnin[0]; rv_in[1] = wnin[1]; rv_in[2] = wnin[2];
	n2 = rv_ib[0] * rv_ib[0] + rv_ib[1] * rv_ib[1] + rv_ib[2] * rv_ib[2];
	if (n2 < 1.0e-8)
	{
		rv_ib0 = 1.0 - n2 * (1.0 / 8.0 - n2 / 384.0);
		s = 1.0 / 2.0 - n2 * (1.0 / 48.0 - n2 / 3840.0);
	}
	else
	{
		n = Safe_sqrt(n2);
		n_2 = n / 2.0;
		rv_ib0 = cos(n_2);
		s = sin(n_2) / Safe_Den(n);
	}
	for (i = 0; i < 3; i++)
	{
		rv_ib[i] = s * rv_ib[i];
	}
	qb1 = qnb0[0] * rv_ib0 - qnb0[1] * rv_ib[0] - qnb0[2] * rv_ib[1] - qnb0[3] * rv_ib[2];
	qb2 = qnb0[0] * rv_ib[0] + qnb0[1] * rv_ib0 + qnb0[2] * rv_ib[2] - qnb0[3] * rv_ib[1];
	qb3 = qnb0[0] * rv_ib[1] + qnb0[2] * rv_ib0 + qnb0[3] * rv_ib[0] - qnb0[1] * rv_ib[2];
	qb4 = qnb0[0] * rv_ib[2] + qnb0[3] * rv_ib0 + qnb0[1] * rv_ib[1] - qnb0[2] * rv_ib[0];

	n2 = rv_in[0] * rv_in[0] + rv_in[1] * rv_in[1] + rv_in[2] * rv_in[2];
	if (n2 < 1.0e-8)
	{
		rv_in0 = 1 - n2 * (1.0 / 8.0 - n2 / 384.0);
		s = -1.0 / 2.0 + n2 * (1.0 / 48.0 - n2 / 3840.0);
	}
	else
	{
		n = Safe_sqrt(n2);
		n_2 = n / 2.0;
		rv_in0 = cos(n_2);
		s = -sin(n_2) / Safe_Den(n);
	}
	for (i = 0; i < 3; i++)
	{
		rv_in[i] = s * rv_in[i];
	}
	qnb1[0] = rv_in0 * qb1 - rv_in[0] * qb2 - rv_in[1] * qb3 - rv_in[2] * qb4;
	qnb1[1] = rv_in0 * qb2 + rv_in[0] * qb1 + rv_in[1] * qb4 - rv_in[2] * qb3;
	qnb1[2] = rv_in0 * qb3 + rv_in[1] * qb1 + rv_in[2] * qb2 - rv_in[0] * qb4;
	qnb1[3] = rv_in0 * qb4 + rv_in[2] * qb1 + rv_in[0] * qb3 - rv_in[1] * qb2;
	n2 = qnb1[0] * qnb1[0] + qnb1[1] * qnb1[1] + qnb1[2] * qnb1[2] + qnb1[3] * qnb1[3];
	if (n2 > 1.000001 || n2 < 0.999999)
	{
		for (i = 0; i < 4; i++)
		{
			qnb1[i] = qnb1[i] / Safe_Den(Safe_sqrt(n2));
		}
	}
	for (i = 0; i < 4; i++)
	{
		qnb0[i] = qnb1[i];
	}
}

void i0fvp(double t, double lat, double  pi0[3])
{
	double wie2_inv, cL, tl, wt, swt, cwt, fcl;
	wie2_inv = 1.0 / (NAVI_ETH_WIE * NAVI_ETH_WIE);
	cL = cos(lat);
	tl = tan(lat);
	wt = NAVI_ETH_WIE * t;
	swt = sin(wt);
	cwt = cos(wt);
	fcl = NAVI_G0 * cL;
	pi0[0] = fcl * wie2_inv * (1 - cwt);
	pi0[1] = fcl * wie2_inv * (wt - swt);
	pi0[2] = fcl * wie2_inv * tl * wt * wt / 2;
}

/*函数功能：根据等效旋转矢量计算转换矩阵
* 输入参数：rv[3]——等效旋转矢量
* 输出参数：m[9]——与等效旋转矢量相对应的转换矩阵
*/
void rv2m(double rv[3], double m[9])
{
	double xx, yy, zz, n2, a, b, arvx, arvy, arvz, bxx, bxy, bxz, byy, byz, bzz, n;

	xx = rv[0] * rv[0];
	yy = rv[1] * rv[1];
	zz = rv[2] * rv[2];
	n2 = xx + yy + zz;
	if (n2 < 1.0e-8)
	{
		a = 1.0 - n2 * (1.0 / 6.0 - n2 / 120.0);
		b = 0.5 - n2 * (1.0 / 24.0 - n2 / 720.0);
	}
	else
	{
		n = Safe_sqrt(n2);
		a = sin(n) / Safe_Den(n);
		b = (1 - cos(n)) / Safe_Den(n2);
	}
	arvx = a * rv[0];
	arvy = a * rv[1];
	arvz = a * rv[2];
	bxx = b * xx;
	bxy = b * rv[0] * rv[1];
	bxz = b * rv[0] * rv[2];
	byy = b * yy;
	byz = b * rv[1] * rv[2];
	bzz = b * zz;

	m[0] = 1.0 - byy - bzz; m[3] = -arvz + bxy; m[6] = arvy + bxz;
	m[1] = arvz + bxy;  m[4] = 1.0 - bxx - bzz; m[7] = -arvx + byz;
	m[2] = -arvy + bxz; m[5] = arvx + byz;  m[8] = 1.0 - bxx - byy;
}

/*函数功能：根据等效旋转矢量转换矢量的坐标系
* 输入参数：rv[3]——等效旋转矢量，vi[3]——需要转换坐标的矢量
* 输出参数：vo[3]——转换坐标系后的矢量
*/
void rotv(double rv[3], double vi[3], double vo[3])
{
	double n2 = { 0.0 }, n = { 0.0 }, s = { 0.0 }, n_2 = { 0.0 }, q1[4] = { 0.0 }, q2[4] = { 0.0 };

	n2 = rv[0] * rv[0] + rv[1] * rv[1] + rv[2] * rv[2];
	if (n2 < 1.0e-8)
	{
		q1[0] = 1.0 - n2 * (1.0 / 8.0 - n2 / 384.0);
		s = 1.0 / 2.0 - n2 * (1.0 / 48.0 - n2 / 3840.0);
	}
	else
	{
		n = Safe_sqrt(n2);
		n_2 = n / 2.0;
		q1[0] = cos(n_2);
		s = sin(n_2) / Safe_Den(n);
	}
	q1[1] = s * rv[0]; q1[2] = s * rv[1]; q1[3] = s * rv[2];
	q2[0] = -q1[1] * vi[0] - q1[2] * vi[1] - q1[3] * vi[2];
	q2[1] = q1[0] * vi[0] + q1[2] * vi[2] - q1[3] * vi[1];
	q2[2] = q1[0] * vi[1] + q1[3] * vi[0] - q1[1] * vi[2];
	q2[3] = q1[0] * vi[2] + q1[1] * vi[1] - q1[2] * vi[0];

	vo[0] = -q2[0] * q1[1] + q2[1] * q1[0] - q2[2] * q1[3] + q2[3] * q1[2];
	vo[1] = -q2[0] * q1[2] + q2[2] * q1[0] - q2[3] * q1[1] + q2[1] * q1[3];
	vo[2] = -q2[0] * q1[3] + q2[3] * q1[0] - q2[1] * q1[2] + q2[2] * q1[1];
}

void rv2q(double rv[3], double q[4])
{
	double n2, s, n;
	n2 = rv[0] * rv[0] + rv[1] * rv[1] + rv[2] * rv[2];
	if (n2 < 1.0e-8)
	{
		q[0] = 1.0 - n2 * (1.0 / 8.0 - n2 / 384.0);
		s = 1.0 / 2.0 - n2 * (1.0 / 48.0 - n2 / 3840.0);
	}
	else
	{
		n = Safe_sqrt(n2);
		q[0] = cos(n / 2.0);
		s = sin(n / 2.0) / Safe_Den(n);
	}
	q[1] = s * rv[0];
	q[2] = s * rv[1];
	q[3] = s * rv[2];
}

void qmul(double q[4], double q1[4], double q2[4])
{
	q[0] = q1[0] * q2[0] - q1[1] * q2[1] - q1[2] * q2[2] - q1[3] * q2[3];
	q[1] = q1[0] * q2[1] + q1[1] * q2[0] + q1[2] * q2[3] - q1[3] * q2[2];
	q[2] = q1[0] * q2[2] + q1[2] * q2[0] + q1[3] * q2[1] - q1[1] * q2[3];
	q[3] = q1[0] * q2[3] + q1[3] * q2[0] + q1[1] * q2[2] - q1[2] * q2[1];
}

/*function: trans vector from b to n by quarters*/
void qmulv(double Qnb[4], double Vector_b[3], double Vector_n[3])
{
	double qo1, qo2, qo3, qo4;
	qo1 = -Qnb[1] * Vector_b[0] - Qnb[2] * Vector_b[1] - Qnb[3] * Vector_b[2];
	qo2 = Qnb[0] * Vector_b[0] + Qnb[2] * Vector_b[2] - Qnb[3] * Vector_b[1];
	qo3 = Qnb[0] * Vector_b[1] + Qnb[3] * Vector_b[0] - Qnb[1] * Vector_b[2];
	qo4 = Qnb[0] * Vector_b[2] + Qnb[1] * Vector_b[1] - Qnb[2] * Vector_b[0];
	Vector_n[0] = -qo1 * Qnb[1] + qo2 * Qnb[0] - qo3 * Qnb[3] + qo4 * Qnb[2];
	Vector_n[1] = -qo1 * Qnb[2] + qo3 * Qnb[0] - qo4 * Qnb[1] + qo2 * Qnb[3];
	Vector_n[2] = -qo1 * Qnb[3] + qo4 * Qnb[0] - qo2 * Qnb[2] + qo3 * Qnb[1];
}

void qdelphi(double q[4], double tmp[3])
{
	double q1[4], q2[4];
	rv2q(tmp, q1);//由角增量计算变化四元数
	qmul(q2, q1, q);//变化四元数q1 左乘 上时刻四元数q
	q[0] = q2[0];
	q[1] = q2[1];
	q[2] = q2[2];
	q[3] = q2[3];
}

/*将四元数转换为等效旋转矢量*/
void q2rv(double *rv, double *q) {
	
	double n2 = 0.0, k = 0.0;
	if (q[0] < 0.0) {
		q[0] = -q[0];
		q[1] = -q[1];
		q[2] = -q[2];
		q[3] = -q[3];
	}
	n2 = Safe_acos(q[0]);
	if (n2 > 1.0e-40) {
		k = 2 * n2 / Safe_Den(sin(n2));
	}
	else {
		k = 2;
	}	
	rv[0] = k * q[1];
	rv[1] = k * q[2];
	rv[2] = k * q[3];
}

// 高性能矩阵乘法，适合高频调用
void Matrix_Mul(unsigned int Lm, unsigned int Ln, unsigned int Rn, double* L_Matrix, double* R_Matrix, double* Out_Matrix)
{
	unsigned int i = 0;
	unsigned int j = 0;
	unsigned int k = 0;
	double lval;
	const double* rptr;
	double* optr;

	// 先将输出矩阵清零，避免sum累加残留
	memset(Out_Matrix, 0, sizeof(double) * Lm * Rn);

	for (i = 0; i < Lm; ++i)
	{
		for (k = 0; k < Ln; ++k)
		{
			lval = L_Matrix[k + i * Ln];
			rptr = &R_Matrix[k * Rn];
			optr = &Out_Matrix[i * Rn];
			for (j = 0; j < Rn; ++j)
			{
				optr[j] += lval * rptr[j];
			}
		}
	}
}

void Matrix_Mul_333(double* L_Matrix, double* R_Matrix, double* Out_Matrix)
{
	Out_Matrix[0] = L_Matrix[0] * R_Matrix[0] + L_Matrix[1] * R_Matrix[3] + L_Matrix[2] * R_Matrix[6];
	Out_Matrix[1] = L_Matrix[0] * R_Matrix[1] + L_Matrix[1] * R_Matrix[4] + L_Matrix[2] * R_Matrix[7];
	Out_Matrix[2] = L_Matrix[0] * R_Matrix[2] + L_Matrix[1] * R_Matrix[5] + L_Matrix[2] * R_Matrix[8];
	Out_Matrix[3] = L_Matrix[3] * R_Matrix[0] + L_Matrix[4] * R_Matrix[3] + L_Matrix[5] * R_Matrix[6];
	Out_Matrix[4] = L_Matrix[3] * R_Matrix[1] + L_Matrix[4] * R_Matrix[4] + L_Matrix[5] * R_Matrix[7];
	Out_Matrix[5] = L_Matrix[3] * R_Matrix[2] + L_Matrix[4] * R_Matrix[5] + L_Matrix[5] * R_Matrix[8];
	Out_Matrix[6] = L_Matrix[6] * R_Matrix[0] + L_Matrix[7] * R_Matrix[3] + L_Matrix[8] * R_Matrix[6];
	Out_Matrix[7] = L_Matrix[6] * R_Matrix[1] + L_Matrix[7] * R_Matrix[4] + L_Matrix[8] * R_Matrix[7];
	Out_Matrix[8] = L_Matrix[6] * R_Matrix[2] + L_Matrix[7] * R_Matrix[5] + L_Matrix[8] * R_Matrix[8];
}

void Matrix_Mul_331(double* L_Matrix, double* R_Matrix, double* Out_Matrix)
{
	Out_Matrix[0] = L_Matrix[0] * R_Matrix[0] + L_Matrix[1] * R_Matrix[1] + L_Matrix[2] * R_Matrix[2];
	Out_Matrix[1] = L_Matrix[3] * R_Matrix[0] + L_Matrix[4] * R_Matrix[1] + L_Matrix[5] * R_Matrix[2];
	Out_Matrix[2] = L_Matrix[6] * R_Matrix[0] + L_Matrix[7] * R_Matrix[1] + L_Matrix[8] * R_Matrix[2];
}

void Matrix_MulConst(unsigned int m, unsigned int n, double* In_Matrix, double Constant, double* Out_Matrix)
{
	unsigned int i = 0, j = 0;
	for (i = 0; i < m; i++)
	{
		for (j = 0; j < n; j++)
		{
			Out_Matrix[i * n + j] = In_Matrix[i * n + j] * Constant;
		}
	}
}

/*function: matrix addition*/
void Matrix_Add(unsigned int m, unsigned int n, double* Matrix1, double* Matrix2, double* Out_Matrix)
{
	unsigned int i = 0, j = 0;
	for (i = 0; i < m; i++)
	{
		for (j = 0; j < n; j++)
		{
			Out_Matrix[i * n + j] = Matrix1[i * n + j] + Matrix2[i * n + j];
		}
	}
}

/*function: matrix subtraction*/
void Matrix_Sub(unsigned int m, unsigned int n, double* Matrix1, double* Matrix2, double* Out_Matrix)
{
	unsigned int i = 0, j = 0;
	for (i = 0; i < m; i++)
	{
		for (j = 0; j < n; j++)
		{
			Out_Matrix[i * n + j] = Matrix1[i * n + j] - Matrix2[i * n + j];
		}
	}
}

/*function: matrix inversion*/
unsigned char Matrix_Inv(double* Matrix, unsigned char n)
{
	unsigned char i = 0, j = 0;
	double tmp = 0.0;
	double a[3][3] = { 0.0 };

	switch (n)
	{
	case 2:
		for (i = 0; i < n; i++)
		{
			for (j = 0; j < n; j++)
			{
				a[i][j] = Matrix[i * n + j];
			}
		}
		memset(Matrix, 0, n * n * sizeof(double));
		tmp = a[0][0] * a[1][1] - a[1][0] * a[0][1];
		if (NAVI_MIN > fabs(tmp))
		{
			return 0;
		}
		else
		{
			tmp = 1.0 / Safe_Den(tmp);
			Matrix[0] = a[1][1] * tmp;
			Matrix[1] = -a[0][1] * tmp;
			Matrix[2] = -a[1][0] * tmp;
			Matrix[3] = a[0][0] * tmp;
			return 1;
		}
	case 3:
		for (i = 0; i < n; i++)
		{
			for (j = 0; j < n; j++)
			{
				a[i][j] = Matrix[i * n + j];
			}
		}
		memset(Matrix, 0, n * n * sizeof(double));
		tmp = a[0][0] * a[1][1] * a[2][2]
			+ a[0][1] * a[1][2] * a[2][0]
			+ a[1][0] * a[2][1] * a[0][2]
			- (a[0][0] * a[1][2] * a[2][1]
				+ a[0][1] * a[1][0] * a[2][2]
				+ a[0][2] * a[1][1] * a[2][0]);
		if (NAVI_MIN > fabs(tmp))
		{
			return 0;
		}
		else
		{
			tmp = 1.0 / Safe_Den(tmp);
			Matrix[0] = (a[1][1] * a[2][2] - a[1][2] * a[2][1]) * tmp;
			Matrix[3] = (a[1][2] * a[2][0] - a[1][0] * a[2][2]) * tmp;
			Matrix[6] = (a[1][0] * a[2][1] - a[1][1] * a[2][0]) * tmp;
			Matrix[1] = (a[0][2] * a[2][1] - a[0][1] * a[2][2]) * tmp;
			Matrix[4] = (a[0][0] * a[2][2] - a[0][2] * a[2][0]) * tmp;
			Matrix[7] = (a[0][1] * a[2][0] - a[0][0] * a[2][1]) * tmp;
			Matrix[2] = (a[0][1] * a[1][2] - a[0][2] * a[1][1]) * tmp;
			Matrix[5] = (a[0][2] * a[1][0] - a[0][0] * a[1][2]) * tmp;
			Matrix[8] = (a[1][1] * a[0][0] - a[0][1] * a[1][0]) * tmp;
			return 1;
		}
	case 4:
		if (Matrix_Inverse(Matrix, n))
		{
			return 1;
		}
		else
		{
			return 0;
		}
	case 6:
		if (Matrix_Inverse(Matrix, n))
		{
			return 1;
		}
		else
		{
			return 0;
		}
	default:
		return 0;
	}
}

/*------------------------------------------------------
 * 函数名称：MatrixInverse
 * 功    能：矩阵求逆(全选主元高斯－约当法)
 * 输入参数：iDim(方阵维数),pdIoMat(指向输入/输出矩阵的指针)
 * 输出参数：pdIoMat(指向输入/输出矩阵的指针)
 * 返 回 值：1(矩阵可逆),0(矩阵不可逆)
 * ------------------------------------------------------*/
bool_t Matrix_Inverse(double* const pdIoMat, const int iDim)
{
	bool_t ret = 1;//返回值
	int iaRowOperation[36] = { 0 };//记录行操作
	int iaColumnOperation[36] = { 0 };//记录列操作
	int i = 0;//循环计数用
	int j = 0;//循环计数用
	int k = 0;//循环计数用
	int l = 0;//下标计数用
	int u = 0;//下标计数用
	int v = 0;//下标计数用
	double dJudgeMent = 0.0;//判断是否为0用
	double dMidRslt = 0.0;//中间变量，用于交换两行(两列)元素以及定位主元
	memset(iaRowOperation, 0, sizeof(iaRowOperation));
	memset(iaColumnOperation, 0, sizeof(iaColumnOperation));
	for (k = 0; k <= iDim - 1; k++)
	{
		dJudgeMent = 0.0;
		//选主元
		for (i = k; i <= iDim - 1; i++)
		{
			for (j = k; j <= iDim - 1; j++)
			{
				l = i * iDim + j;
				dMidRslt = fabs(pdIoMat[l]);
				if (dMidRslt > dJudgeMent)
				{
					dJudgeMent = dMidRslt;
					iaRowOperation[k] = i; //记录主元所在的行
					iaColumnOperation[k] = j;//记录主元所在的列
				}
				else
				{
					;//空
				}
			}
		}
		//判断主元是否为0
		if (fabs(dJudgeMent) <= NAVI_MIN)
		{
			ret = 0;
		}
		else
		{
			if (iaRowOperation[k] != k)//交换行
			{
				for (j = 0; j <= iDim - 1; j++)
				{
					u = k * iDim + j;
					v = iaRowOperation[k] * iDim + j;
					dMidRslt = pdIoMat[u];
					pdIoMat[u] = pdIoMat[v];
					pdIoMat[v] = dMidRslt;
				}
			}
			else
			{
				;//空
			}
			if (iaColumnOperation[k] != k)//交换列
			{
				for (i = 0; i <= iDim - 1; i++)
				{
					u = i * iDim + k;
					v = i * iDim + iaColumnOperation[k];
					dMidRslt = pdIoMat[u];
					pdIoMat[u] = pdIoMat[v];
					pdIoMat[v] = dMidRslt;
				}
			}
			else
			{
				;//空
			}
			l = k * iDim + k;
			pdIoMat[l] = 1.0 / Safe_Den(pdIoMat[l]);
			for (j = 0; j <= iDim - 1; j++)//变换主元所在行除主元外其他元素
			{
				if (j != k)
				{
					u = k * iDim + j;
					pdIoMat[u] = pdIoMat[u] * pdIoMat[l];
				}
				else
				{
					;//空
				}
			}
			for (i = 0; i <= iDim - 1; i++)//变换除去主元所在行、列各元素外的其他元素
			{
				if (i != k)
				{
					for (j = 0; j <= iDim - 1; j++)
					{
						if (j != k)
						{
							u = i * iDim + j;
							pdIoMat[u] = pdIoMat[u] - pdIoMat[i * iDim + k] * pdIoMat[k * iDim + j];
						}
						else
						{
							;//空
						}
					}
				}
				else
				{
					;//空
				}
			}
			for (i = 0; i <= iDim - 1; i++)//变换主元所在列除主元外其他元素
			{
				if (i != k)
				{
					u = i * iDim + k;
					pdIoMat[u] = -pdIoMat[u] * pdIoMat[l];
				}
				else
				{
					;//空
				}
			}
			ret = 1;
		}
	}
	for (k = iDim - 1; k >= 0; k--)
	{
		if (iaColumnOperation[k] != k)
		{
			for (j = 0; j <= iDim - 1; j++)
			{
				u = k * iDim + j;
				v = iaColumnOperation[k] * iDim + j;
				dMidRslt = pdIoMat[u];
				pdIoMat[u] = pdIoMat[v];
				pdIoMat[v] = dMidRslt;
			}
		}
		else
		{
			;//空
		}
		if (iaRowOperation[k] != k)
		{
			for (i = 0; i <= iDim - 1; i++)
			{
				u = i * iDim + k;
				v = i * iDim + iaRowOperation[k];
				dMidRslt = pdIoMat[u];
				pdIoMat[u] = pdIoMat[v];
				pdIoMat[v] = dMidRslt;
			}
		}
		else
		{
			;//空
		}
	}
	return ret;
}

/*function: matrix transposition*/
void Matrix_Trans(unsigned int m, unsigned int n, double* In_Matrix, double* Out_Matrix)
{
	unsigned int i = 0, j = 0;
	for (i = 0; i < m; i++)
	{
		for (j = 0; j < n; j++)
		{
			Out_Matrix[j * m + i] = In_Matrix[i * n + j];
		}
	}
}

/*function: matrix_A * matrix_B * transposition of matrix_A */
void Matrix_ABAT(unsigned int Am, unsigned int An, double* Matrix_A, double* Matrix_B, double* Out_Matrix)
{
	double TempMA[255] = { 0.0 };
	double TempMB[255] = { 0.0 };

	Matrix_Mul(Am, An, An, Matrix_A, Matrix_B, TempMA);
	Matrix_Trans(Am, An, Matrix_A, TempMB);
	Matrix_Mul(Am, An, Am, TempMA, TempMB, Out_Matrix);
}

void cros(double a[3], double b[3], double c[3])
{
	c[0] = a[1] * b[2] - a[2] * b[1];
	c[1] = a[2] * b[0] - a[0] * b[2];
	c[2] = a[0] * b[1] - a[1] * b[0];
}

double norm3(double data[3])
{
	double nm;
	nm = Safe_sqrt(data[0] * data[0] + data[1] * data[1] + data[2] * data[2]);
	return nm;
}

double norm4(double data[4])
{
	double nm;
	nm = Safe_sqrt(data[0] * data[0] + data[1] * data[1] + data[2] * data[2] + data[3] * data[3]);
	return nm;
}

/*get the skew-symmetric matrix according to vector*/
void Matrix_SkewSy(double constant, double* Vec, double* skew_symmetric_matrix)
{
	skew_symmetric_matrix[0] = 0.0;     skew_symmetric_matrix[1] = -Vec[2] * constant; skew_symmetric_matrix[2] = Vec[1] * constant;
	skew_symmetric_matrix[3] = Vec[2] * constant;  skew_symmetric_matrix[4] = 0.0;     skew_symmetric_matrix[5] = -Vec[0] * constant;
	skew_symmetric_matrix[6] = -Vec[1] * constant; skew_symmetric_matrix[7] = Vec[0] * constant;  skew_symmetric_matrix[8] = 0.0;
}

/*source*/
void Matrix_Copy(unsigned char m_orig, unsigned char n_orig, unsigned char m, unsigned char n, unsigned char k, double* Mat_dest, double* Mat_sour)
{
	unsigned char i = 0, j = 0;
	for (i = 0; i < m; i++)
	{
		for (j = 0; j < n; j++)
		{
			Mat_dest[m_orig * k + n_orig + i * k + j] = Mat_sour[i * m + j];
		}
	}
}

bool_t JudgeLIM_ImuData(double* ImuOmg, double* ImuAcc)
{
	unsigned char i = 0;
	for (i = 0; i < 3; ++i) {
		if (fabs(ImuOmg[i]) > ST_IMU_OMG || fabs(ImuAcc[i]) > ST_IMU_ACC) {
			return 0;
		}
	}
	return 1;
}

bool_t JudgeEff_FULL(double* GPS, double* SINS)
{
	unsigned char i = 0;
	double tmp[6];
	double vel_err_max = NAVI_EFF_FULL_VEL;
	double pos_err_max = NAVI_EFF_FULL_POS;

	Matrix_Sub(1, 6, GPS, SINS, tmp);

	// 速度分量判断
	for (i = 0; i < 3; ++i) {
		if (fabs(tmp[i]) >= vel_err_max) {
			return 0;
		}
	}
	// 位置分量判断（经纬度需乘以NAVI_GLVRE）
	if (fabs(tmp[3]) * NAVI_GLVRE >= pos_err_max) return 0;
	if (fabs(tmp[4]) * NAVI_GLVRE >= pos_err_max) return 0;
	if (fabs(tmp[5]) >= pos_err_max) return 0;

	return 1;
}

bool_t JudgeEff_DELTA(double* GPS_Delta, double* SINS_Delta)
{
	// 详细步骤：
	// 1. 计算GPS_Delta隨INS_Delta的差值，存入tmp数组
	// 2. 检查速度误差（前三项）是否小于阈值vel_err_max
	// 3. 检查位置误差（后三项，纬度/经度需乘NAVI_GLVRE）是否小于阈值pos_err_max
	// 4. 满足所有条件返回1，否则返回0
	unsigned char i = 0;
	double tmp[6] = { 0.0 };
	double vel_err_max = NAVI_EFF_DELTA_VEL;
	double pos_err_max = NAVI_EFF_DELTA_POS;

	// 计算差值
	Matrix_Sub(1, 6, GPS_Delta, SINS_Delta, tmp);

	// 速度误差判断
	for (i = 0; i < 3; ++i) {
		if (fabs(tmp[i]) >= vel_err_max) {
			return 0;
		}
	}
	// 位置误差判断（纬度/经度需乘以NAVI_GLVRE）
	for (i = 3; i < 5; ++i) {
		if (fabs(tmp[i]) * NAVI_GLVRE >= pos_err_max) {
			return 0;
		}
	}
	if (fabs(tmp[5]) >= pos_err_max) {
		return 0;
	}
	return 1;
}

bool_t JudgeLIM_Xk_VP(double* Xk)
{
	bool_t tmp_vel = 0, tmp_pos = 0;
	//0:超限  1：不超限
	tmp_vel = JudgeLIM_Xk_Vel(Xk + 3);
	tmp_pos = JudgeLIM_Xk_Pos(Xk + 6);
	//返回值0：超限  1：不超限
	return ((1 == tmp_vel) && (1 == tmp_pos));
}

bool_t JudgeLIM_Xk_AVP(double* Xk)
{
	bool_t tmp_phi = 0, tmp_vel = 0, tmp_pos = 0;
	//0:超限  1：不超限
	tmp_phi = JudgeLIM_Xk_Phi(Xk);
	tmp_vel = JudgeLIM_Xk_Vel(Xk + 3);
	tmp_pos = JudgeLIM_Xk_Pos(Xk + 6);
	//返回值0：超限  1：不超限
	return ((1 == tmp_phi) && (1 == tmp_vel) && (1 == tmp_pos));
}

bool_t JudgeLIM_Xk_AVPED(double* Xk)
{
	bool_t tmp_phi = 0, tmp_vel = 0, tmp_pos = 0, tmp_eb = 0, tmp_db = 0;
	//0:超限  1：不超限
	tmp_phi = JudgeLIM_Xk_Phi(Xk);
	tmp_vel = JudgeLIM_Xk_Vel(Xk + 3);
	tmp_pos = JudgeLIM_Xk_Pos(Xk + 6);
	tmp_eb = JudgeLIM_Xk_EB(Xk + 9);
	tmp_db = JudgeLIM_Xk_DB(Xk + 12);
	//返回值0：超限  1：不超限
	return ((1 == tmp_phi) && (1 == tmp_vel) && (1 == tmp_pos) && (1 == tmp_eb) && (1 == tmp_db));
}

bool_t JudgeLIM_Xk_Phi(double* Xk_phi)
{
	unsigned char i = 0;
	double att_err_max = NAVI_ATT_FIX_LIM;
	bool_t within_limit = 1;
	// 合并判断和约束，减少分支和重复代码
	for (i = 0; i < 3; ++i) {
		if (fabs(Xk_phi[i]) > att_err_max) {
			Constraint(&Xk_phi[i], att_err_max);
			within_limit = 0;
		}
	}
	return within_limit;
}

bool_t JudgeLIM_Xk_Vel(double* Xk_vel)
{
	unsigned char i = 0;
	double vel_err_max = NAVI_VEL_FIX_LIM;
	bool_t within_limit = 1;
	for (i = 0; i < 3; ++i) {
		if (fabs(Xk_vel[i]) > vel_err_max) {
			Constraint(&Xk_vel[i], vel_err_max);
			within_limit = 0;
		}
	}
	return within_limit;
}

bool_t JudgeLIM_Xk_Pos(double* Xk_pos)
{
	unsigned char i = 0;
	double pos_err_max = NAVI_POS_FIX_LIM;
	bool_t within_limit = 1;
	for (i = 0; i < 3; ++i) {
		if (fabs(Xk_pos[i]) > pos_err_max) {
			Constraint(&Xk_pos[i], pos_err_max);
			within_limit = 0;
		}
	}
	return within_limit;
}

bool_t JudgeLIM_Xk_EB(double* Xk_eb)
{
	unsigned char i = 0;
	double eb_err_max = NAVI_SCALE_XkLIM * NAVI_KF_EB;
	bool_t within_limit = 1;
	for (i = 0; i < 3; ++i) {
		if (fabs(Xk_eb[i]) > eb_err_max) {
			Constraint(&Xk_eb[i], eb_err_max);
			within_limit = 0;
		}
	}
	return within_limit;
}

bool_t JudgeLIM_Xk_DB(double* Xk_db)
{
	unsigned char i = 0;
	double db_err_max = NAVI_SCALE_XkLIM * NAVI_KF_DB;
	bool_t within_limit = 1;
	for (i = 0; i < 3; ++i) {
		if (fabs(Xk_db[i]) > db_err_max) {
			Constraint(&Xk_db[i], db_err_max);
			within_limit = 0;
		}
	}
	return within_limit;
}

bool_t JudgeLIM_Pxx(double* Pxx, double* Limitition)
{
	unsigned char i = 0, cnt = 0;
	const double scale = NAVI_SCALE_PxxLIM;
	double limit = 0.0, diag = 0.0;
	for (i = 0; i < NAVI_KF_DX; ++i)
	{
		limit = scale * Limitition[i];
		diag = Pxx[i * NAVI_KF_DX + i];
		if (diag > limit)
		{
			diag = limit;
			Pxx[i * NAVI_KF_DX + i] = diag;
			++cnt;
		}
	}
	return cnt == 0 ? 1 : 0;
}

void Constraint(double* value, double limit)
{
    if (*value > limit) {
        *value = limit;
    } else if (*value < -limit) {
        *value = -limit;
    }
}

void Pxx_Constrain(unsigned char i, double* Pxx, bool_t* state, double* pmin, double* pmax, unsigned char dx)
{
	double* p = &Pxx[i * dx + i];

	if ((*p <= pmax[i]) && (*p >= pmin[i]))
	{
		return;   // 未超限则直接返回
	}
	else if (*p > pmax[i])
	{
		*p = pmax[i] * 0.9;
		state[i] = 1;
	}
	else
	{
		*p = pmin[i] * 1.1;
		state[i] = 0;
	}
	return;
}

void Diffusion_avp(N_SYS* avp_Nsys, G_SYS* avp_Gsys, A_SYS* avp_Asys, E_SYS* avp_Esys, EARTH* Eth, ATT_MISSILE* Attsys, SINS_DATA* Data_SINS, double Lat0, double Lon0, double Alt0, double Azi0, double ASys_Time)
{
	if (!avp_Esys->Cege_flg)
	{
		avp_Esys->Cege_flg = 1;
		Cal_Cege(Lat0, Lon0, Azi0, avp_Esys->Ceg, avp_Esys->Cge);
		EthDist_LaunchZero(&Eth->ethLat, &Eth->ecdis, Eth->ecdis_XYZ, Lat0, Azi0);
	}
	avp_Nsys->Pos[0] = Data_SINS->Lat;
	avp_Nsys->Pos[1] = Data_SINS->Lon;
	avp_Nsys->Pos[2] = Data_SINS->Alt;
	memcpy(avp_Nsys->Vel, Data_SINS->Venu, 3 * sizeof(double));
	memcpy(avp_Nsys->Cnb, Data_SINS->Cnb_no_fix, 9 * sizeof(double));
	memcpy(avp_Nsys->Cbn, Data_SINS->Cbn_no_fix, 9 * sizeof(double));

	/*n_ENU to e_ECEF*/
	ENUToE_avp(avp_Nsys->Pos, avp_Nsys->Vel, avp_Esys->Pos, avp_Esys->Vel, avp_Esys->Cen, avp_Esys->Cne);
	Matrix_Mul_333(avp_Nsys->Cbn, avp_Esys->Cne, avp_Esys->Cbe);
	Matrix_Mul_333(Data_SINS->Cbn, avp_Esys->Cne, avp_Esys->Cbe_fix);
	Matrix_Trans(3, 3, avp_Esys->Cbe, avp_Esys->Ceb);
	Matrix_Trans(3, 3, avp_Esys->Cbe_fix, avp_Esys->Ceb_fix);

	/*e_ECEF to g_G*/
	EtoG_avp(avp_Esys->Pos, avp_Esys->Vel, avp_Gsys->Pos, avp_Gsys->Vel, Eth->ecdis_XYZ, avp_Esys->Cge);
	Matrix_Mul_333(avp_Esys->Cge, avp_Esys->Ceb, avp_Gsys->Cgb);
	Matrix_Mul_333(avp_Esys->Cge, avp_Esys->Ceb_fix, avp_Gsys->Cgb_fix);
	Matrix_Trans(3, 3, avp_Gsys->Cgb, avp_Gsys->Cbg);

	/*n_ENU to g_G*/
	Matrix_Mul_333(avp_Esys->Cne, avp_Esys->Ceg, avp_Gsys->Cng);
	Matrix_Trans(3, 3, avp_Gsys->Cng, avp_Gsys->Cgn);

	/*g_G to a_A*/
	GToA_avp(avp_Gsys->Pos, avp_Gsys->Vel, avp_Asys->Pos, avp_Asys->Vel, Eth->ecdis_XYZ, Eth->Cnvctd_Vel,
		Lat0, Azi0, ASys_Time, avp_Asys->Cag, avp_Asys->Cga);
	Matrix_Mul_333(avp_Asys->Cag, avp_Gsys->Cgb, avp_Asys->Cab);
	Matrix_Mul_333(avp_Asys->Cag, avp_Gsys->Cgb_fix, avp_Asys->Cab_fix);
	Matrix_Trans(3, 3, avp_Asys->Cab, avp_Asys->Cba);
	Matrix_Trans(3, 3, avp_Asys->Cab_fix, avp_Asys->Cba_fix);

	/*n_ENU to a_A*/
	Matrix_Mul_333(avp_Gsys->Cng, avp_Asys->Cga, avp_Asys->Cna);
	Matrix_Trans(3, 3, avp_Asys->Cna, avp_Asys->Can);

	/*C_NUEtoFUR = C_RFUtoFUR * C_ENUtoRFU * C_NUEtoENU, C_ENUtoRFU is Cbn*/
	Attsys->C_NUEtoFUR[0] = avp_Nsys->Cbn[4]; Attsys->C_NUEtoFUR[1] = avp_Nsys->Cbn[5]; Attsys->C_NUEtoFUR[2] = avp_Nsys->Cbn[3];
	Attsys->C_NUEtoFUR[3] = avp_Nsys->Cbn[7]; Attsys->C_NUEtoFUR[4] = avp_Nsys->Cbn[8]; Attsys->C_NUEtoFUR[5] = avp_Nsys->Cbn[6];
	Attsys->C_NUEtoFUR[6] = avp_Nsys->Cbn[1]; Attsys->C_NUEtoFUR[7] = avp_Nsys->Cbn[2]; Attsys->C_NUEtoFUR[8] = avp_Nsys->Cbn[0];

	/*C_GtoFUR = C_RFUtoFUR * C_GtoRFU, C_GtoRFU is Cbg*/
	Attsys->C_GtoFUR[0] = avp_Gsys->Cbg[3]; Attsys->C_GtoFUR[1] = avp_Gsys->Cbg[4]; Attsys->C_GtoFUR[2] = avp_Gsys->Cbg[5];
	Attsys->C_GtoFUR[3] = avp_Gsys->Cbg[6]; Attsys->C_GtoFUR[4] = avp_Gsys->Cbg[7]; Attsys->C_GtoFUR[5] = avp_Gsys->Cbg[8];
	Attsys->C_GtoFUR[6] = avp_Gsys->Cbg[0]; Attsys->C_GtoFUR[7] = avp_Gsys->Cbg[1]; Attsys->C_GtoFUR[8] = avp_Gsys->Cbg[2];

	/*C_AtoFUR = C_RFUtoFUR * C_AtoRFU, C_AtoRFU is Cba*/
	Attsys->C_AtoFUR[0] = avp_Asys->Cba[3]; Attsys->C_AtoFUR[1] = avp_Asys->Cba[4]; Attsys->C_AtoFUR[2] = avp_Asys->Cba[5];
	Attsys->C_AtoFUR[3] = avp_Asys->Cba[6]; Attsys->C_AtoFUR[4] = avp_Asys->Cba[7]; Attsys->C_AtoFUR[5] = avp_Asys->Cba[8];
	Attsys->C_AtoFUR[6] = avp_Asys->Cba[0]; Attsys->C_AtoFUR[7] = avp_Asys->Cba[1]; Attsys->C_AtoFUR[8] = avp_Asys->Cba[2];

	Attsys->C_AtoFUR_fix[0] = avp_Asys->Cba_fix[3]; Attsys->C_AtoFUR_fix[1] = avp_Asys->Cba_fix[4]; Attsys->C_AtoFUR_fix[2] = avp_Asys->Cba_fix[5];
	Attsys->C_AtoFUR_fix[3] = avp_Asys->Cba_fix[6]; Attsys->C_AtoFUR_fix[4] = avp_Asys->Cba_fix[7]; Attsys->C_AtoFUR_fix[5] = avp_Asys->Cba_fix[8];
	Attsys->C_AtoFUR_fix[6] = avp_Asys->Cba_fix[0]; Attsys->C_AtoFUR_fix[7] = avp_Asys->Cba_fix[1]; Attsys->C_AtoFUR_fix[8] = avp_Asys->Cba_fix[2];

	/*Attitude Transformation*/
	memcpy(Attsys->ENUtoRFU_312, Data_SINS->Att_no_fix, 3 * sizeof(double));
	Trans_Cbn2Att(Attsys->C_NUEtoFUR, Attsys->NUEtoFUR_231, (unsigned int)231);
	Trans_Cbn2Att(Attsys->C_GtoFUR, Attsys->GtoFUR_321, (unsigned int)321);
	Trans_Cbn2Att(Attsys->C_AtoFUR, Attsys->AtoFUR_321, (unsigned int)321);
	Trans_Cbn2Att(Attsys->C_AtoFUR_fix, Attsys->AtoFUR_321_fix, (unsigned int)321);
}
void EthDist_LaunchZero(double* ethLat, double* ecdis, double* ecdis_XYZ, double Lat0, double Azi0)
{
	double Mid = 0.0;

	*ethLat = atan((1 - NAVI_GLVE2) * tan(Lat0));
	Mid = Safe_sqrt(1 - NAVI_GLVE2 * cos(*ethLat) * cos(*ethLat));
	*ecdis = NAVI_GLVRE * (1 - NAVI_GLVF) / Safe_Den(Mid);

	ecdis_XYZ[0] = -1.0 * *ecdis * sin(Lat0 - *ethLat) * cos(Azi0);
	ecdis_XYZ[1] = *ecdis * cos(Lat0 - *ethLat);
	ecdis_XYZ[2] = *ecdis * sin(Lat0 - *ethLat) * sin(Azi0);
}
void ConvextedVel(double* Cnvctd_Vel, double* ecdis_XYZ, double* Pos_a, double Lat0, double Azi0)
{
	Cnvctd_Vel[0] = NAVI_ETH_WIE * (sin(Lat0) * (ecdis_XYZ[2] + Pos_a[2]) + cos(Lat0) * sin(Azi0) * (ecdis_XYZ[1] + Pos_a[1]));
	Cnvctd_Vel[1] = NAVI_ETH_WIE * (-cos(Lat0) * sin(Azi0) * (ecdis_XYZ[0] + Pos_a[0]) - cos(Lat0) * cos(Azi0) * (ecdis_XYZ[2] + Pos_a[2]));
	Cnvctd_Vel[2] = NAVI_ETH_WIE * (cos(Lat0) * cos(Azi0) * (ecdis_XYZ[1] + Pos_a[1]) - sin(Lat0) * (ecdis_XYZ[0] + Pos_a[0]));
}
void ENUToE_avp(double* Pos_n, double* Vel_n, double* Pos_e, double* Vel_e, double* Cen, double* Cne)
{
	double dRn = 0.0;//RN
	double dCos_Lat = 0.0;//纬度余弦值
	double dSin_Lat = 0.0;//纬度正弦值
	double dCos_Lon = 0.0;//经度余弦值
	double dSin_Lon = 0.0;//经度正弦值
	dCos_Lat = cos(Pos_n[0]);//计算纬度余弦值
	dSin_Lat = sin(Pos_n[0]);//计算纬度正弦值
	dCos_Lon = cos(Pos_n[1]);//计算经度余弦值
	dSin_Lon = sin(Pos_n[1]);//计算经度正弦值
	dRn = NAVI_GLVRE / Safe_sqrt(1 - NAVI_GLVE2 * dSin_Lat * dSin_Lat);
	//Pos_e[3](ECEF坐标系下位置的三个分量)
	Pos_e[0] = (dRn + Pos_n[2]) * dCos_Lat * dCos_Lon;
	Pos_e[1] = (dRn + Pos_n[2]) * dCos_Lat * dSin_Lon;
	Pos_e[2] = (dRn * (1 - NAVI_GLVE2) + Pos_n[2]) * dSin_Lat;
	//daEtoENU[9](ECEF坐标系到东北天坐标系的转换矩阵)
	Cne[0] = -dSin_Lon;
	Cne[1] = dCos_Lon;
	Cne[2] = 0;
	Cne[3] = -dSin_Lat * dCos_Lon;
	Cne[4] = -dSin_Lat * dSin_Lon;
	Cne[5] = dCos_Lat;
	Cne[6] = dCos_Lat * dCos_Lon;
	Cne[7] = dCos_Lat * dSin_Lon;
	Cne[8] = dSin_Lat;
	//求daEtoENU矩阵的转置矩阵,存储在daENUtoE矩阵中
	Matrix_Trans(3, 3, Cne, Cen);
	//矩阵乘法 Vel_e=daENUtoE*Vel_n
	Matrix_Mul(3, 3, 1, Cen, Vel_n, Vel_e);
}
void EToENU_avp(double* Pos_e, double* Vel_e, double* Pos_n, double* Vel_n)
{
	double dEarth_p = 0.0;//地心地固坐标系转换到地理坐标系参数p
	double dEarth_b = 0.0;//地心地固坐标系转换到地理坐标系参数b
	double dEtoENU_sinJ = 0.0;//地心地固坐标系转换到地理坐标系参数sinJ
	double dEtoENU_cosJ = 0.0;//地心地固坐标系转换到地理坐标系参数cosJ
	double dEtoENU_e1 = 0.0;//地心地固坐标系转换到地理坐标系参数e1
	double dCos_Lat = 0.0;//纬度余弦值
	double dSin_Lat = 0.0;//纬度正弦值
	double dCos_Lon = 0.0;//经度余弦值
	double dSin_Lon = 0.0;//经度正弦值
	double Cne[9] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
	dEarth_p = Safe_sqrt(Pos_e[0] * Pos_e[0] + Pos_e[1] * Pos_e[1]);
	dEarth_b = NAVI_GLVRE * Safe_sqrt(1 - NAVI_GLVE2);
	dEtoENU_sinJ = Pos_e[2] * NAVI_GLVRE / Safe_Den(Safe_sqrt((Pos_e[2] * NAVI_GLVRE) * (Pos_e[2] * NAVI_GLVRE) + (dEarth_p * dEarth_b) * (dEarth_p * dEarth_b)));
	dEtoENU_cosJ = dEarth_p * dEarth_b / Safe_Den(Safe_sqrt((Pos_e[2] * NAVI_GLVRE) * (Pos_e[2] * NAVI_GLVRE) + (dEarth_p * dEarth_b) * (dEarth_p * dEarth_b)));
	dEtoENU_e1 = (NAVI_GLVRE / Safe_Den(dEarth_b)) * (NAVI_GLVRE / Safe_Den(dEarth_b)) - 1;
	//纬度
	Pos_n[0] = Safe_atan2((Pos_e[2] + dEtoENU_e1 * dEarth_b * dEtoENU_sinJ * dEtoENU_sinJ * dEtoENU_sinJ),
		(double)(dEarth_p - NAVI_GLVE2 * NAVI_GLVRE * dEtoENU_cosJ * dEtoENU_cosJ * dEtoENU_cosJ));
	//纬度余弦值
	dCos_Lat = cos(Pos_n[0]);
	//纬度正弦值
	dSin_Lat = sin(Pos_n[0]);
	//经度
	Pos_n[1] = Safe_atan2(Pos_e[1], Pos_e[0]);
	//经度余弦值
	dCos_Lon = cos(Pos_n[1]);
	//经度正弦值
	dSin_Lon = sin(Pos_n[1]);
	//高度
	Pos_n[2] = dEarth_p / Safe_Den(dCos_Lat) - NAVI_GLVRE / Safe_Den(Safe_sqrt(1 - NAVI_GLVE2 * dSin_Lat * dSin_Lat));
	//EtoENU[9]是ECEF坐标系到ENU坐标系的转换矩阵
	Cne[0] = -dSin_Lon;
	Cne[1] = dCos_Lon;
	Cne[2] = 0;
	Cne[3] = -dSin_Lat * dCos_Lon;
	Cne[4] = -dSin_Lat * dSin_Lon;
	Cne[5] = dCos_Lat;
	Cne[6] = dCos_Lat * dCos_Lon;
	Cne[7] = dCos_Lat * dSin_Lon;
	Cne[8] = dSin_Lat;
	//矩阵乘法  Vel_n=dEtoENU*Vel_e
	Matrix_Mul(3, 3, 1, Cne, Vel_e, Vel_n);
}
void Cal_Cege(double Lat0, double Lon0, double A0, double* Ceg, double* Cge)
{
	double dCos_Azi = 0.0;//射击方位角余弦值
	double dSin_Azi = 0.0;//射击方位角正弦值
	double dCos_Lat = 0.0;//纬度余弦值
	double dSin_Lat = 0.0;//纬度正弦值
	double dCos_Lon = 0.0;//经度余弦值
	double dSin_Lon = 0.0;//经度正弦值

	dCos_Azi = cos(A0);//求射击方位角余弦值
	dSin_Azi = sin(A0);//求射击方位角正弦值
	dCos_Lat = cos(Lat0);//求纬度余弦值
	dSin_Lat = sin(Lat0);//求纬度正弦值
	dCos_Lon = cos(Lon0);//求经度余弦值
	dSin_Lon = sin(Lon0);//求经度正弦值
	//daGtoE[9]是发射坐标系到ECEF坐标系的转换矩阵
	Ceg[0] = -dCos_Azi * dSin_Lat * dCos_Lon - dSin_Azi * dSin_Lon;
	Ceg[1] = dCos_Lat * dCos_Lon;
	Ceg[2] = dSin_Azi * dSin_Lat * dCos_Lon - dCos_Azi * dSin_Lon;
	Ceg[3] = -dCos_Azi * dSin_Lat * dSin_Lon + dSin_Azi * dCos_Lon;
	Ceg[4] = dCos_Lat * dSin_Lon;
	Ceg[5] = dSin_Azi * dSin_Lat * dSin_Lon + dCos_Azi * dCos_Lon;
	Ceg[6] = dCos_Azi * dCos_Lat;
	Ceg[7] = dSin_Lat;
	Ceg[8] = -dSin_Azi * dCos_Lat;
	//矩阵求转置  daEtoG=(daGtoE)^T
	Matrix_Trans(3, 3, Ceg, Cge);
}
void GToA_avp(double* Pos_g, double* Vel_g, double* Pos_a, double* Vel_a, double* ecdis_XYZ, double* Cnvctd_Vel, double Lat0, double Azi0, double ASys_Time, double* Cag, double* Cga)
{
	double dEarth_Bx = 0.0;//发射点参数bx
	double dEarth_By = 0.0;//发射点参数by
	double dEarth_Bz = 0.0;//发射点参数bz
	double dtime = 0.0;//时间
	double dCos_WieT = 0.0;//地球自转角速度Wie乘以时间,求余弦值
	double dSin_WieT = 0.0;//地球自转角速度Wie乘以时间,求正弦值
	double Pos_g_tmp[3] = { 0.0,0.0,0.0 };
	dtime = ASys_Time;//发惯系建立时间
	dCos_WieT = cos(NAVI_ETH_WIE * dtime);
	dSin_WieT = sin(NAVI_ETH_WIE * dtime);
	dEarth_Bx = cos(Lat0) * cos(Azi0);
	dEarth_By = sin(Lat0);
	dEarth_Bz = -cos(Lat0) * sin(Azi0);
	//daAtoG[9]是发射惯性系到发射坐标系的转换矩阵
	Cga[0] = 1 - (1 - dEarth_Bx * dEarth_Bx) * (1 - dCos_WieT);
	Cga[1] = dEarth_Bx * dEarth_By * (1 - dCos_WieT) + dEarth_Bz * dSin_WieT;
	Cga[2] = dEarth_Bx * dEarth_Bz * (1 - dCos_WieT) - dEarth_By * dSin_WieT;
	Cga[3] = dEarth_By * dEarth_Bx * (1 - dCos_WieT) - dEarth_Bz * dSin_WieT;
	Cga[4] = 1 - (1 - dEarth_By * dEarth_By) * (1 - dCos_WieT);
	Cga[5] = dEarth_By * dEarth_Bz * (1 - dCos_WieT) + dEarth_Bx * dSin_WieT;
	Cga[6] = dEarth_Bz * dEarth_Bx * (1 - dCos_WieT) + dEarth_By * dSin_WieT;
	Cga[7] = dEarth_Bz * dEarth_By * (1 - dCos_WieT) - dEarth_Bx * dSin_WieT;
	Cga[8] = 1 - (1 - dEarth_Bz * dEarth_Bz) * (1 - dCos_WieT);
	//矩阵求转置
	Matrix_Trans(3, 3, Cga, Cag);
	//矩阵乘法 Pos_a=daGtoA*Pos_g
	Pos_g_tmp[0] = Pos_g[0] + ecdis_XYZ[0];
	Pos_g_tmp[1] = Pos_g[1] + ecdis_XYZ[1];
	Pos_g_tmp[2] = Pos_g[2] + ecdis_XYZ[2];
	Matrix_Mul(3, 3, 1, Cag, Pos_g_tmp, Pos_a);
	Pos_a[0] = Pos_a[0] - ecdis_XYZ[0];
	Pos_a[1] = Pos_a[1] - ecdis_XYZ[1];
	Pos_a[2] = Pos_a[2] - ecdis_XYZ[2];
	//矩阵乘法 Vel_a=daGtoA*Vel_g
	Matrix_Mul(3, 3, 1, Cag, Vel_g, Vel_a);
	//计算地球牵连速度
	ConvextedVel(Cnvctd_Vel, ecdis_XYZ, Pos_a, Lat0, Azi0);
	Vel_a[0] = Vel_a[0] + Cnvctd_Vel[0];
	Vel_a[1] = Vel_a[1] + Cnvctd_Vel[1];
	Vel_a[2] = Vel_a[2] + Cnvctd_Vel[2];
}
void AToG_avp(double* Pos_a, double* Vel_a, double* Pos_g, double* Vel_g, double* ecdis_XYZ, double* Cnvctd_Vel, double Lat0, double Azi0, double ASys_Time, double* Cga, double* Cag)
{
	double Pos_a_tmp[3] = { 0.0,0.0,0.0 };//发惯系位置
	double Vel_a_tmp[3] = { 0.0,0.0,0.0 };//发惯系速度
	double dCosWieT = 0.0;//地球自转角速度Wie乘以时间,求余弦值
	double dSin_WieT = 0.0;//地球自转角速度Wie乘以时间,求正弦值
	double dEarth_Bx = 0.0;//发射点参数bx
	double dEarth_By = 0.0;//发射点参数by
	double dEarth_Bz = 0.0;//发射点参数bz
	dCosWieT = cos(NAVI_ETH_WIE * ASys_Time);//地球自转角速度Wie乘以时间,求余弦值
	dSin_WieT = sin(NAVI_ETH_WIE * ASys_Time);//地球自转角速度Wie乘以时间,求正弦值
	dEarth_Bx = cos(Lat0) * cos(Azi0);
	dEarth_By = sin(Lat0);
	dEarth_Bz = -cos(Lat0) * sin(Azi0);
	//Cga[9]是发射惯性系到发射坐标系的转换矩阵
	Cga[0] = 1 - (1 - dEarth_Bx * dEarth_Bx) * (1 - dCosWieT);
	Cga[1] = dEarth_Bx * dEarth_By * (1 - dCosWieT) + dEarth_Bz * dSin_WieT;
	Cga[2] = dEarth_Bx * dEarth_Bz * (1 - dCosWieT) - dEarth_By * dSin_WieT;
	Cga[3] = dEarth_By * dEarth_Bx * (1 - dCosWieT) - dEarth_Bz * dSin_WieT;
	Cga[4] = 1 - (1 - dEarth_By * dEarth_By) * (1 - dCosWieT);
	Cga[5] = dEarth_By * dEarth_Bz * (1 - dCosWieT) + dEarth_Bx * dSin_WieT;
	Cga[6] = dEarth_Bz * dEarth_Bx * (1 - dCosWieT) + dEarth_By * dSin_WieT;
	Cga[7] = dEarth_Bz * dEarth_By * (1 - dCosWieT) - dEarth_Bx * dSin_WieT;
	Cga[8] = 1 - (1 - dEarth_Bz * dEarth_Bz) * (1 - dCosWieT);
	//Cag 矩阵求转置
	Matrix_Trans(3, 3, Cga, Cag);

	Pos_a_tmp[0] = Pos_a[0] + ecdis_XYZ[0];
	Pos_a_tmp[1] = Pos_a[1] + ecdis_XYZ[1];
	Pos_a_tmp[2] = Pos_a[2] + ecdis_XYZ[2];
	//矩阵乘法 Pos_g=Cga*daPos_A
	Matrix_Mul(3, 3, 1, Cga, Pos_a_tmp, Pos_g);
	Pos_g[0] = Pos_g[0] - ecdis_XYZ[0];
	Pos_g[1] = Pos_g[1] - ecdis_XYZ[1];
	Pos_g[2] = Pos_g[2] - ecdis_XYZ[2];
	//计算地球牵连速度
	ConvextedVel(Cnvctd_Vel, ecdis_XYZ, Pos_a, Lat0, Azi0);
	Vel_a_tmp[0] = Vel_a[0] - Cnvctd_Vel[0];
	Vel_a_tmp[1] = Vel_a[1] - Cnvctd_Vel[1];
	Vel_a_tmp[2] = Vel_a[2] - Cnvctd_Vel[2];
	//矩阵乘法 Vel_g=Cga*daVelo_A
	Matrix_Mul(3, 3, 1, Cga, Vel_a_tmp, Vel_g);
}
void EtoG_avp(double* Pos_e, double* Vel_e, double* Pos_g, double* Vel_g, double* ecdis_XYZ, double* Cge)
{
	double Pos_g_tmp[3] = { 0.0,0.0,0.0 };
	Matrix_Mul(3, 3, 1, Cge, Pos_e, Pos_g_tmp);
	Pos_g[0] = Pos_g_tmp[0] - ecdis_XYZ[0];
	Pos_g[1] = Pos_g_tmp[1] - ecdis_XYZ[1];
	Pos_g[2] = Pos_g_tmp[2] - ecdis_XYZ[2];
	Matrix_Mul(3, 3, 1, Cge, Vel_e, Vel_g);
}
void GtoE_avp(double* Pos_g, double* Vel_g, double* Pos_e, double* Vel_e, double* ecdis_XYZ, double* Ceg)
{
	double Pos_g_tmp[3] = { 0.0,0.0,0.0 };
	Pos_g_tmp[0] = Pos_g[0] + ecdis_XYZ[0];
	Pos_g_tmp[1] = Pos_g[1] + ecdis_XYZ[1];
	Pos_g_tmp[2] = Pos_g[2] + ecdis_XYZ[2];
	Matrix_Mul(3, 3, 1, Ceg, Pos_g_tmp, Pos_e);
	Matrix_Mul(3, 3, 1, Ceg, Vel_g, Vel_e);
}
double Cal_Range(double* Pos_g, double* ecdis_XYZ)
{

	double cosbeta = 0.0;
	double r = 0.0;
	double beta = 0.0;  //弹下点对应射程角
	//计算发射系下地心矢径
	r = Safe_sqrt((Pos_g[0] + ecdis_XYZ[0]) * (Pos_g[0] + ecdis_XYZ[0]) +
		(Pos_g[1] + ecdis_XYZ[1]) * (Pos_g[1] + ecdis_XYZ[1]) +
		(Pos_g[2] + ecdis_XYZ[2]) * (Pos_g[2] + ecdis_XYZ[2]));

	//弹下点对应的射程角的余弦值
	cosbeta = (ecdis_XYZ[0] * (Pos_g[0] + ecdis_XYZ[0]) +
		ecdis_XYZ[1] * (Pos_g[1] + ecdis_XYZ[1]) +
		ecdis_XYZ[2] * (Pos_g[2] + ecdis_XYZ[2])) /
		Safe_Den(r) / Safe_Den(norm3(ecdis_XYZ));
	//求出弹下点对应的射程角
	beta = Safe_acos(cosbeta);

	//把航程/行程赋值给结构体
	return (beta * 6371004.0);
}
