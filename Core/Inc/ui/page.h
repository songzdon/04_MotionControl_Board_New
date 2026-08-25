#ifndef UI_PAGE_H
#define UI_PAGE_H

#include "lvgl.h"
#include "ui/input.h"
#include <stdint.h>
#include <stdbool.h>

/* 页面基类：MFC 式页面接口（纯 C 函数指针表模拟虚表） */
typedef struct PageBase_s PageBase_t;

typedef struct {
    void (*create)(PageBase_t *self);                         /* 构建对象树（仅一次） */
    void (*show)(PageBase_t *self);                           /* 进入前台 */
    void (*hide)(PageBase_t *self);                           /* 离开前台 */
    bool (*refresh)(PageBase_t *self);                        /* 数据刷新，返回 true=有变化需重绘 */
    bool (*input)(PageBase_t *self, const InputEvent_t *evt); /* 统一输入，返回 true=已处理 */
    void (*timer)(PageBase_t *self);                          /* 预留 20ms 节拍 */
} PageOps_t;

struct PageBase_s {
    uint8_t  id;
    const char *name;
    lv_obj_t *root;      /* 页面根对象 */
    bool      active;    /* 是否前台（由主应用维护） */
    const PageOps_t *ops;
    void     *priv;      /* 页面私有数据 */
};

#endif /* UI_PAGE_H */
