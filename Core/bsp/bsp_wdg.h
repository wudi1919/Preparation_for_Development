//
// 独立看门狗（IWDG1）的低层封装。
//

#ifndef H7_PREPARED_DEVELOPMENT_BSP_WDG_H
#define H7_PREPARED_DEVELOPMENT_BSP_WDG_H

#ifdef __cplusplus
extern "C" {
#endif

/* 初始化调试暂停等 IWDG 相关行为；必须在 main 初始化阶段调用。 */
void bsp_wdg_init(void);

/* 喂一次 IWDG1（约 2s 超时）。 */
void bsp_wdg_feed(void);

#ifdef __cplusplus
}
#endif

#endif /* H7_PREPARED_DEVELOPMENT_BSP_WDG_H */
