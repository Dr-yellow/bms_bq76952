#include "bms_analysis.h"

BMS_AnalysisDataTypedef BMS_AnalysisData;
static bool sampled, anchored, resting, settling, corrected, tempReady;
static uint32_t lastTick, restStart, idleStart;
static float lastTemp;
static double previousCharge, originCharge, remainingAh;
static bool baselineReady, chargeReadFailed;

// 三元锂电池 SOC开路电压法计算数据表
// static const uint16_t SocOcvTab[101] = {
//     3282,                                                       // 0%~1%
//     3309, 3334, 3357, 3378, 3398, 3417, 3434, 3449, 3464, 3477, // 0%~10%
//     3489, 3500, 3510, 3520, 3528, 3536, 3543, 3549, 3555, 3561, // 11%~20%
//     3566, 3571, 3575, 3579, 3583, 3586, 3590, 3593, 3596, 3599, // 21%~30%
//     3602, 3605, 3608, 3611, 3615, 3618, 3621, 3624, 3628, 3632, // 31%~40%
//     3636, 3640, 3644, 3648, 3653, 3658, 3663, 3668, 3674, 3679, // 41%~50%
//     3685, 3691, 3698, 3704, 3711, 3718, 3725, 3733, 3741, 3748, // 51%~60%
//     3756, 3765, 3773, 3782, 3791, 3800, 3809, 3818, 3827, 3837, // 61%~70%
//     3847, 3857, 3867, 3877, 3887, 3897, 3908, 3919, 3929, 3940, // 71%~80%
//     3951, 3962, 3973, 3985, 3996, 4008, 4019, 4031, 4043, 4055, // 81%~90%
//     4067, 4080, 4092, 4105, 4118, 4131, 4145, 4158, 4172, 4185, // 91~100%
// };
// 按 SOC 等间隔排列，单位 mV；由初始化数据推导长度，避免尾部补零。
static const uint16_t SocOcvTab[] = {
    3000, 3000, 3000, 3000, 3000, 3000, 3000, 3000, 3000, 3000, 3000, 3000,
    3000, 3000, 3000, 3000, 3000, 3000, 3000, 3000, 3000, 3000, 3000, 3000,
    3000, 3000, 3000, 3000, 3000, 3000, 3000, 3000, 3009, 3033, 3057, 3079,
    3101, 3123, 3143, 3163, 3182, 3201, 3219, 3237, 3253, 3270, 3286, 3301,
    3316, 3330, 3344, 3357, 3370, 3382, 3394, 3406, 3417, 3428, 3438, 3448,
    3458, 3467, 3476, 3484, 3493, 3500, 3508, 3515, 3522, 3529, 3536, 3542,
    3548, 3554, 3559, 3565, 3570, 3575, 3579, 3584, 3588, 3592, 3596, 3600,
    3603, 3607, 3610, 3613, 3616, 3619, 3622, 3624, 3627, 3629, 3631, 3633,
    3635, 3637, 3639, 3641, 3642, 3644, 3646, 3647, 3648, 3650, 3651, 3652,
    3653, 3654, 3655, 3656, 3657, 3658, 3658, 3659, 3660, 3661, 3661, 3662,
    3662, 3663, 3663, 3664, 3664, 3665, 3665, 3666, 3666, 3667, 3667, 3667,
    3668, 3668, 3668, 3669, 3669, 3669, 3670, 3670, 3670, 3671, 3671, 3671,
    3672, 3672, 3672, 3673, 3673, 3674, 3674, 3674, 3675, 3675, 3675, 3676,
    3676, 3677, 3677, 3677, 3678, 3678, 3679, 3679, 3680, 3680, 3681, 3681,
    3682, 3682, 3683, 3683, 3684, 3684, 3685, 3685, 3686, 3686, 3687, 3688,
    3688, 3689, 3689, 3690, 3691, 3691, 3692, 3693, 3693, 3694, 3695, 3695,
    3696, 3697, 3697, 3698, 3699, 3699, 3700, 3701, 3702, 3702, 3703, 3704,
    3704, 3705, 3706, 3707, 3707, 3708, 3709, 3710, 3710, 3711, 3712, 3712,
    3713, 3714, 3715, 3715, 3716, 3717, 3718, 3718, 3719, 3720, 3720, 3721,
    3722, 3723, 3723, 3724, 3725, 3725, 3726, 3727, 3727, 3728, 3729, 3729,
    3730, 3731, 3731, 3732, 3732, 3733, 3734, 3734, 3735, 3736, 3736, 3737,
    3737, 3738, 3738, 3739, 3739, 3740, 3740, 3741, 3741, 3742, 3742, 3743,
    3743, 3744, 3744, 3745, 3745, 3746, 3746, 3746, 3747, 3747, 3748, 3748,
    3748, 3749, 3749, 3749, 3750, 3750, 3750, 3751, 3751, 3751, 3752, 3752,
    3752, 3752, 3753, 3753, 3753, 3753, 3754, 3754, 3754, 3754, 3754, 3755,
    3755, 3755, 3755, 3755, 3756, 3756, 3756, 3756, 3756, 3756, 3756, 3756,
    3757, 3757, 3757, 3757, 3757, 3757, 3757, 3757, 3757, 3757, 3757, 3757,
    3758, 3758, 3758, 3758, 3758, 3758, 3758, 3758, 3758, 3758, 3758, 3758,
    3758, 3758, 3758, 3758, 3758, 3758, 3758, 3758, 3758, 3758, 3758, 3758,
    3758, 3758, 3758, 3758, 3758, 3758, 3758, 3758, 3758, 3758, 3758, 3758,
    3758, 3758, 3758, 3758, 3759, 3759, 3759, 3759, 3759, 3759, 3759, 3759,
    3759, 3759, 3759, 3759, 3759, 3759, 3759, 3759, 3759, 3759, 3760, 3760,
    3760, 3760, 3760, 3760, 3760, 3760, 3760, 3761, 3761, 3761, 3761, 3761,
    3761, 3761, 3762, 3762, 3762, 3762, 3762, 3762, 3763, 3763, 3763, 3763,
    3763, 3764, 3764, 3764, 3764, 3765, 3765, 3765, 3765, 3766, 3766, 3766,
    3766, 3767, 3767, 3767, 3768, 3768, 3768, 3769, 3769, 3769, 3770, 3770,
    3770, 3771, 3771, 3772, 3772, 3772, 3773, 3773, 3773, 3774, 3774, 3775,
    3775, 3776, 3776, 3776, 3777, 3777, 3778, 3778, 3779, 3779, 3780, 3780,
    3781, 3781, 3782, 3782, 3783, 3783, 3784, 3784, 3785, 3785, 3786, 3786,
    3787, 3787, 3788, 3788, 3789, 3790, 3790, 3791, 3791, 3792, 3792, 3793,
    3794, 3794, 3795, 3795, 3796, 3796, 3797, 3798, 3798, 3799, 3799, 3800,
    3801, 3801, 3802, 3802, 3803, 3804, 3804, 3805, 3806, 3806, 3807, 3807,
    3808, 3809, 3809, 3810, 3811, 3811, 3812, 3812, 3813, 3814, 3814, 3815,
    3816, 3816, 3817, 3817, 3818, 3819, 3819, 3820, 3821, 3821, 3822, 3822,
    3823, 3824, 3824, 3825, 3825, 3826, 3827, 3827, 3828, 3829, 3829, 3830,
    3830, 3831, 3832, 3832, 3833, 3833, 3834, 3834, 3835, 3836, 3836, 3837,
    3837, 3838, 3838, 3839, 3840, 3840, 3841, 3841, 3842, 3842, 3843, 3843,
    3844, 3845, 3845, 3846, 3846, 3847, 3847, 3848, 3848, 3849, 3849, 3850,
    3850, 3851, 3851, 3852, 3852, 3853, 3853, 3854, 3854, 3855, 3855, 3856,
    3856, 3857, 3857, 3858, 3858, 3858, 3859, 3859, 3860, 3860, 3861, 3861,
    3862, 3862, 3862, 3863, 3863, 3864, 3864, 3865, 3865, 3865, 3866, 3866,
    3867, 3867, 3868, 3868, 3868, 3869, 3869, 3870, 3870, 3870, 3871, 3871,
    3872, 3872, 3872, 3873, 3873, 3874, 3874, 3874, 3875, 3875, 3876, 3876,
    3876, 3877, 3877, 3878, 3878, 3878, 3879, 3879, 3879, 3880, 3880, 3881,
    3881, 3881, 3882, 3882, 3883, 3883, 3883, 3884, 3884, 3885, 3885, 3885,
    3886, 3886, 3887, 3887, 3888, 3888, 3888, 3889, 3889, 3890, 3890, 3891,
    3891, 3891, 3892, 3892, 3893, 3893, 3894, 3894, 3895, 3895, 3896, 3896,
    3897, 3897, 3898, 3898, 3899, 3899, 3900, 3900, 3901, 3901, 3902, 3902,
    3903, 3903, 3904, 3904, 3905, 3905, 3906, 3907, 3907, 3908, 3908, 3909,
    3910, 3910, 3911, 3911, 3912, 3913, 3913, 3914, 3915, 3915, 3916, 3916,
    3917, 3918, 3918, 3919, 3920, 3921, 3921, 3922, 3923, 3923, 3924, 3925,
    3925, 3926, 3927, 3928, 3928, 3929, 3930, 3931, 3932, 3932, 3933, 3934,
    3935, 3936, 3936, 3937, 3938, 3939, 3940, 3940, 3941, 3942, 3943, 3944,
    3945, 3946, 3946, 3947, 3948, 3949, 3950, 3951, 3952, 3953, 3954, 3955,
    3955, 3956, 3957, 3958, 3959, 3960, 3961, 3962, 3963, 3964, 3965, 3966,
    3967, 3968, 3969, 3970, 3971, 3972, 3973, 3974, 3975, 3976, 3977, 3978,
    3979, 3980, 3981, 3982, 3983, 3984, 3985, 3986, 3987, 3988, 3989, 3990,
    3991, 3992, 3993, 3994, 3995, 3996, 3997, 3998, 3999, 4000, 4001, 4002,
    4003, 4004, 4005, 4006, 4008, 4009, 4010, 4011, 4012, 4013, 4014, 4015,
    4016, 4017, 4018, 4019, 4020, 4021, 4022, 4023, 4024, 4025, 4026, 4027,
    4028, 4029, 4030, 4031, 4032, 4033, 4034, 4035, 4036, 4037, 4038, 4039,
    4040, 4041, 4042, 4043, 4044, 4045, 4046, 4047, 4048, 4049, 4050, 4051,
    4052, 4053, 4054, 4055, 4055, 4056, 4057, 4058, 4059, 4060, 4061, 4062,
    4063, 4064, 4065, 4066, 4067, 4068, 4068, 4069, 4070, 4071, 4072, 4073,
    4074, 4075, 4076, 4077, 4078, 4078, 4079, 4080, 4081, 4082, 4083, 4084,
    4085, 4086, 4087, 4087, 4088, 4089, 4090, 4091, 4092, 4093, 4094, 4095,
    4096, 4096, 4097, 4098, 4099, 4100, 4101, 4102, 4103, 4104, 4105, 4106,
    4107, 4108, 4109, 4110, 4111, 4112, 4113, 4113, 4114, 4115, 4116, 4117,
    4119, 4120, 4121, 4122, 4123, 4124, 4125, 4126, 4127, 4128, 4129, 4130,
    4131, 4132, 4133, 4135, 4136, 4137, 4138, 4139, 4140, 4142, 4143, 4144,
    4145, 4146, 4148, 4149, 4150, 4151, 4153, 4154, 4155, 4156, 4158, 4159,
    4160, 4162, 4163, 4164, 4166, 4167, 4168, 4170, 4171, 4172, 4174, 4175,
    4176, 4178, 4179, 4181, 4182, 4183, 4185, 4186, 4187, 4189, 4190, 4192,
    4193, 4194, 4196, 4197, 4198, // [998] SOC 99.8% // [999] SOC 99.9% //
                                  // [1000] SOC 100.0%
};

/** @brief 将 DASTATUS6 中的小端四字节字段解码为无符号整数。 */
static uint32_t ReadLE32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}

/** @brief 解析有符号整数和 Q32 小数，扣除复位偏置，单位为 userAh。 */
static double ReadCharge(const uint8_t *data) {
  return (int32_t)ReadLE32(data) + ReadLE32(data + 4) / 4294967296.0 - 0.5;
}

/** @brief 启动监控前复位库仑计；若命令失败则以首个有效读数为相对零点。 */
void BMS_AnalysisInit(void) {
  BMS_AnalysisData = (BMS_AnalysisDataTypedef){
      .CapacityRated = BMS_BATTERY_CAPACITY,
      .CapacityReal = BMS_BATTERY_CAPACITY,
  };
  sampled = anchored = resting = settling = corrected = tempReady = false;
  originCharge = previousCharge = remainingAh = 0;
  // ZHCU948B §4.3：只在启动时发送一次，不在采样过程中清零。
  baselineReady = CommandSubcommands(RESET_PASSQ);
  chargeReadFailed = false;
  debug_printf("Analysis: Rated=%lu mAh RESET_PASSQ=%s\r\n",
               (unsigned long)(BMS_AnalysisData.CapacityRated * 1000 + 0.5f),
               baselineReady ? "OK" : "failed, using relative baseline");
}

/** @brief 在三元锂单体开路电压表中二分查找，线性插值得到 0～1 的 SOC。 */
static float BMS_AnalysisOcvToSoc(float volts) {
  const unsigned last = sizeof SocOcvTab / sizeof SocOcvTab[0] - 1U;
  // 采样原始分辨率为 1 mV，避免浮点换算误差使相同电压落在平台两侧。
  long mv = (long)(volts * 1000.0f + 0.5f);
  debug_printf("Analysis: OCV=%ld mV intervals=%u\r\n", mv, last);
  unsigned lo = 0, hi = last;
  if (mv <= SocOcvTab[lo])
    return 0;
  if (mv >= SocOcvTab[hi])
    return 1;
  // 重复电压取最右匹配点，保证插值区间满足 Tab[lo] <= mv < Tab[hi]。
  while (hi - lo > 1) {
    unsigned mid = (lo + hi) / 2;
    if (mv < SocOcvTab[mid])
      hi = mid;
    else
      lo = mid;
  }
  float fraction = (float)(mv - SocOcvTab[lo]) / (SocOcvTab[hi] - SocOcvTab[lo]);
  return (lo + fraction) / last;
}
// 根据单体电芯最低电压计算出soc值,用于上电和长时间静止状态下的校准
// static uint16_t BMS_AnalysisOcvToSoc(mv mv)
// {
//   debug_printf("voltage=%d\r\n",voltage);

// 	uint16_t soc = 0;

// 	if (voltage <= SocOcvTab[0])
// 	{
// 		soc  = 0;
// 	}
// 	else if (voltage >= SocOcvTab[100])
// 	{
// 		soc = 1000;
// 	}
// 	else
// 	{
// 		uint16_t index = right_bound(SocOcvTab, 0, 100, voltage);
//   debug_printf("index voltage=%d\r\n",index);

// 		if (voltage == SocOcvTab[index])
// 		{
// 			// 整数SOC值
// 			soc = index * 10;
// 		}
// 		else
// 		{
// 			// 计算百分比后的小数点
// 			soc = index * 10 + (( SocOcvTab[index] - voltage) * 10)
// / (SocOcvTab[index] - SocOcvTab[index + 1]);
// 		}
// 	}

// 	return soc;
// }

/** @brief 用当前电荷样本标定 SOC，同步更新剩余容量和积分起点。 */
bool BMS_AnalysisSetSOC(float soc) {
  BMS_AnalysisDataTypedef *a = &BMS_AnalysisData;
  if (!a->ChargeValid || !(soc >= 0 && soc <= 1) || !(a->CapacityReal > 0))
    return false;
  a->SOC = soc;
  remainingAh = (double)soc * a->CapacityReal;
  a->CapacityRemain = remainingAh;
  anchored = a->SOCValid = true;
  return true;
}

/** @brief 仅使用 TS1 电芯温度，首次或变化至少 1 ℃ 时按经验曲线调整容量。 */
static void BMS_AnalysisTempCal(const BMS_MonitorDataTypedef *s) {
  if (!s->TempValid[0])
    return;
  float t = s->CellTemp[0];
  if (tempReady && t - lastTemp < 1 && lastTemp - t < 1)
    return;
  tempReady = true;
  lastTemp = t;
  int ratio = t >= 25    ? 1
              : t >= 10  ? 2
              : t >= 0   ? 3
              : t >= -20 ? 4
              : t >= -30 ? 5
                         : 6;
  float rate = 1000 + ratio * (t - 25);
  if (rate < 750)
    rate = 750;
  if (rate > 1050)
    rate = 1050;
  BMS_AnalysisDataTypedef *a = &BMS_AnalysisData;
  float capacity = a->CapacityRated * rate / 1000.0f;
  if (anchored)
    remainingAh *= (double)capacity / a->CapacityReal;
  a->CapacityReal = capacity;
}

/** @brief 计算有效电芯的平均值、极差、最高最低电压和有符号电池组功率。 */
static void BMS_AnalysisEasy(const BMS_MonitorDataTypedef *s) {
  BMS_AnalysisDataTypedef *a = &BMS_AnalysisData;
  a->VoltageValid = s->CellValid;
  if (s->CellValid) {
    float sum = 0;
    for (unsigned i = 0; i < BMS_CELL_MAX; ++i)
      sum += s->CellVoltage[i];
    a->AverageVoltage = sum / BMS_CELL_MAX;
    a->CellVoltMin = s->CellData[0].CellVoltage;
    a->CellVoltMax = s->CellData[BMS_CELL_MAX - 1].CellVoltage;
    a->MaxVoltageDifference = a->CellVoltMax - a->CellVoltMin;
  }
  a->PowerValid = s->StackValid && s->CurrentValid;
  if (a->PowerValid)
    a->PowerReal = s->BatteryVoltage * s->BatteryCurrent;
}

/** @brief 静置满指定时间且自动均衡停止并完成电压回升后，只校准一次。 */
static void CheckRest(uint32_t now, uint32_t hz) {
  if (corrected)
    return;
  if (!resting) {
    resting = true;
    restStart = now;
    settling = false;
  }
  if (now - restStart < (uint64_t)SLEEP_TIMEOUT_MS * hz / 1000U) {
    settling = false;
    return;
  }
  // 0x0083 非零表示有均衡通道或读取失败，均不能用于 OCV 校准。
  if (BQ769x2_ReadRegister(CB_ACTIVE_CELLS, 2U) != 0U) {
    settling = false;
    return;
  }
  if (!settling) {
    idleStart = now;
    settling = true;
  }
  if (now - idleStart >=
      ((uint64_t)BALANCE_VOLT_RISE_DELAY * hz + 999U) / 1000U) {
    corrected =
        BMS_AnalysisSetSOC(BMS_AnalysisOcvToSoc(BMS_AnalysisData.CellVoltMin));
    if (corrected)
      debug_printf("Analysis: rest OCV calibrated\r\n");
  }
}

/** @brief
 * 每轮刷新电压和功率，每秒按硬件累计电荷差更新容量，不阻塞保护任务等待静置。 */
void BMS_AnalysisUpdate(const BMS_MonitorDataTypedef *s, float currentUnitA) {
  BMS_AnalysisDataTypedef *a = &BMS_AnalysisData;
  BMS_AnalysisEasy(s);
  bool idle = s->CellValid && s->CurrentValid &&
              s->BatteryCurrent >= -ACTIVE_CURRENT_A &&
              s->BatteryCurrent <= ACTIVE_CURRENT_A;
  if (!idle)
    resting = settling = corrected = false;
  uint32_t now = osKernelGetTickCount(), hz = osKernelGetTickFreq();
  if (sampled && now - lastTick < hz)
    return;
  sampled = true;
  lastTick = now;
  uint8_t data[32];
  a->ChargeValid = a->SOCValid = false;
  if (!(currentUnitA > 0) || BQ76952_ReadDAStatus6(data) != BQ_STATUS_OK) {
    if (!chargeReadFailed)
      debug_printf("Analysis: PASSQ unavailable, SOC invalid\r\n");
    chargeReadFailed = true;
    resting = settling = false;
    return;
  }
  if (chargeReadFailed)
    debug_printf("Analysis: PASSQ recovered\r\n");
  chargeReadFailed = false;

  // ZHCU948B 表 4-6：累计电荷已由芯片积分，无需再乘采样周期或除以 3600。
  double charge = ReadCharge(data);
  uint32_t seconds = ReadLE32(data + 8);
  if (!baselineReady || seconds < a->ElapsedSeconds) {
    debug_printf("Analysis: new PASSQ baseline at %lu s\r\n",
                 (unsigned long)seconds);
    originCharge = charge;
    baselineReady = true;
    anchored = resting = settling = corrected = false;
  }
  a->ElapsedSeconds = seconds;
  a->NetChargeAh = (charge - originCharge) * currentUnitA;
  a->ChargeValid = true;
  double deltaAh = (charge - previousCharge) * currentUnitA;
  previousCharge = charge;
  BMS_AnalysisTempCal(s);
  if (!anchored) {
    // 首次有效最低单体电压仅作上电估算，不重复计入采样前的电荷。
    if (!s->CellValid ||
        !BMS_AnalysisSetSOC(BMS_AnalysisOcvToSoc(a->CellVoltMin)))
      return;
    debug_printf("Analysis: initial OCV Min=%lu mV SOC=%lu.%lu%%\r\n",
                 (unsigned long)(a->CellVoltMin * 1000 + 0.5f),
                 (unsigned long)(a->SOC * 1000 + 0.5f) / 10,
                 (unsigned long)(a->SOC * 1000 + 0.5f) % 10);
  } else {
    remainingAh += deltaAh;
    if (remainingAh < 0)
      remainingAh = 0;
    if (remainingAh > a->CapacityReal)
      remainingAh = a->CapacityReal;
    a->CapacityRemain = remainingAh;
    a->SOC = remainingAh / a->CapacityReal;
    a->SOCValid = true;
  }

  if (!idle)
    return;
  if (a->CellVoltMin >= BMS_ProtectParam.OVProtect)
    BMS_AnalysisSetSOC(1);
  else if (a->CellVoltMin <= BMS_ProtectParam.UVProtect)
    BMS_AnalysisSetSOC(0);
  else
    CheckRest(now, hz);
}
