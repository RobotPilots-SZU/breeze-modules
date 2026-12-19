# Breeze Modules - Tuning

这是模块内集成的调参模块, 旨在实现这些目标:

- 模块仅声明调参配置, 杜绝散装调试
- KConfig开关后直接集成到模块中, 几乎不侵入模块主线和应用层逻辑 
- 支持VOFA+, zephyr shell, 以及自制上位机

## 设计思路

极简设计:

- 协议: 只用JustFloat.
- 扁平: 不嵌套命令结构, 通过名字+字段能定位到目标
- 声明式: 只需要定义数据就能开调

### 命令

提供这几种命令:

- 读写参数
- 发现参数
- inspect参数, 实际上为打开vofa端口并绑定rtt和channel

## 使用方法

### Zephyr Shell

读取参数

```sh
tune get <实例>.<属性>
```

写入参数

```sh
tune set <实例>.<属性> <值>
```

发现参数

```sh
# 列出所有可用示例
tune ls
# 列出目标实例中的所有参数
tune ls <实例>
```

启动和关闭观测
```sh
# 启动
tune ins on
# 关闭
tune ins off
```

在指定Channel观测属性

```sh
tune ins <Channel> <实例>.<属性>
```

移除观测

```sh
# 移除单个观测
tune ins <Channel> -
# 移除全部观测
tune ins -
```
