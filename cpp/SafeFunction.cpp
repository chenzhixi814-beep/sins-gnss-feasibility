#include <math.h>
#include <cmath>
#include <string.h>
#include "navi_algorithm.h"
#include "SafeFunction.h"

double Safe_Den(double Den)
{
	if (isnan(Den) || isinf(Den)) {
		return NAVI_MIN; // 或者返回一个默认值
	}
	if (fabs(Den) < NAVI_MIN)
	{
		return (Den < 0.0) ? -NAVI_MIN : NAVI_MIN;
	}
	return Den;
}
double Safe_asin(double input)
{
	if (isnan(input) || isinf(input)) {
		return 0.0; // 或者返回一个默认值
	}
	if (fabs(input) > 1.0) {
		return (input > 0.0) ? (0.5 * NAVI_PI) : (-0.5 * NAVI_PI);
	}
	return asin(input);
}
double Safe_acos(double input)
{
	if (isnan(input) || isinf(input)) {
		return 0.0; // 或者返回一个默认值
	}
	if (fabs(input) > 1.0) {
		return (input > 0.0) ? 0.0 : NAVI_PI;
	}
	return acos(input);
}
double Safe_sqrt(double input)
{
	if (isnan(input)||isinf(input)) {
		return 0.0; // 或者返回一个默认值
	}
	return (input < 0.0) ? 0.0 : sqrt(input); // 对负数返回 0.0，而不是取绝对值
}

double Safe_atan2(double y, double x) {
	if (isnan(y) || isnan(x)) {
		return 0.0; // 或者返回一个默认值
	}
	if (isinf(y) || isinf(x)) {
		return 0.0; // 或者返回一个默认值
	}
	if (fabs(y) < NAVI_MIN && fabs(x) < NAVI_MIN) {
		return 0.0; // 或者返回一个默认值
	}
	if (fabs(y) > NAVI_MAX || fabs(x) > NAVI_MAX) {
		// 对输入进行归一化
		y = y / NAVI_MAX;
		x = x / NAVI_MAX;
	}
	return atan2(y, x);
}