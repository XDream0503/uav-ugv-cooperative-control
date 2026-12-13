#ifndef _LIGHT_STRIP_H_
#define _LIGHT_STRIP_H_

#include "zf_common_typedef.h"
#include "zf_driver_pwm.h"

/* core2 cm7_0 灯光 PWM owner：^ 形定位灯条调光。
 *
 * 默认值以宏定义形式给出，便于实测后修改。
 * ^ 灯条实际引脚仍以 LIGHT_STRIP_PWM_CHANNEL 占位，硬件确认后需同步 PINOUT；
 *
 * 占空比映射：
 *   brightness_pct (0~100) → 暗 → 亮
 *   写入寄存器 = brightness_pct * (PWM_DUTY_MAX / 100) = brightness_pct * 100
 *
 * 亮度调节入口（PRODUCTION 大类）：已移入板载菜单 WAIT/HOME 快调（chassisMenu.c），
 *   菜单提交 working copy 后由 core2Runtime 调 lightStripSetBrightness 热生效，
 *   亮度随参数仓库显式保存到 flash；core0Loop.c 上电按活动参数初始化。
 *   lightStripKeyScan 下方独立 5 键绑定函数保留为 API，但 PRODUCTION 不再挂载（5 键归菜单导航）。
 *
 * lightStripKeyScan 独立按键绑定（menuKey 5 键短按，KEY_1=P19_4..KEY_5=P20_3；当前未挂载）：
 *   KEY_1 = 复位为 LIGHT_STRIP_DEFAULT_BRIGHTNESS
 *   KEY_2 = -LIGHT_STRIP_STEP_COARSE （粗调减）
 *   KEY_3 = -LIGHT_STRIP_STEP_FINE   （微调减）
 *   KEY_4 = +LIGHT_STRIP_STEP_FINE   （微调加）
 *   KEY_5 = +LIGHT_STRIP_STEP_COARSE （粗调加）
 */

#define LIGHT_STRIP_PWM_FREQ_HZ        (20000u)
#define LIGHT_STRIP_DEFAULT_BRIGHTNESS (60.0f)
#define LIGHT_STRIP_BRIGHTNESS_MIN     (0u)
#define LIGHT_STRIP_BRIGHTNESS_MAX     (100u)
#define LIGHT_STRIP_STEP_FINE          (1u)
#define LIGHT_STRIP_STEP_COARSE        (10u)

/* PWM 通道引脚 LIGHT_STRIP_PWM_CHANNEL 见 pinMap.h */

void lightStripInit(void);
void lightStripSetBrightness(uint8_t pct);

/* 独立按键调亮度 API：消费 menuKey 5 键事件更新亮度并刷新 PWM。
 * 注：PRODUCTION 已改用菜单 WAIT/HOME 快调亮度，core0Loop.c 不再挂载本函数（防与菜单争 5 键）。保留备用。 */
void lightStripKeyScan(void);

#endif /* _LIGHT_STRIP_H_ */
