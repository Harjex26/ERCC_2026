#ifndef __APP_CONFIG_H__
#define __APP_CONFIG_H__

/*
 * 应用层调试总开关
 * ----------------------------------------------------------------------------
 * 全工程的“功能裁剪”开关都集中在这里，改完重新编译即可生效：
 *   WHEEL_DISABLE : 1 = 关闭轮子（左右轮不再输出 PWM 脉宽，车不动）
 *   TRACK_DISABLE : 1 = 关闭寻敌（attackTask 不调用 enemy_track，不按测距方位驱动轮子；
 *                         蜂鸣器照常按测距结果响）
 *   BOUNDARY_DISABLE : 1 = 关闭出界检测（attackTask 不再读取灰度出界状态，
 *                         不做出界旋转/直走修正，只按 TRACK_DISABLE 决定寻敌或停车）
 * 默认值都写 0 = 全功能正常。
 * 也可以不改文件，直接在编译参数里加 -DWHEEL_DISABLE=1 / -DTRACK_DISABLE=1 / -DBOUNDARY_DISABLE=1 覆盖。
 * ----------------------------------------------------------------------------
 */

/* 轮子总开关：1 = 关闭轮子 */
#ifndef WHEEL_DISABLE
#define WHEEL_DISABLE   0
#endif

/* 寻敌总开关：1 = 关闭寻敌 */
#ifndef TRACK_DISABLE
#define TRACK_DISABLE   0
#endif

/* 出界检测总开关：1 = 关闭灰度出界检测（不转、不直走修正） */
#ifndef BOUNDARY_DISABLE
#define BOUNDARY_DISABLE   0
#endif

#endif /* __APP_CONFIG_H__ */
