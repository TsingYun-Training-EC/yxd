# BoardLink 双板通信

## 快速使用

### 1. 定义数据类型

在`BoardLinkTask.h`里，找到`Board Link Data Definitions`区域，修改结构体成员为你要传输的数据。

以云台->底盘为例：

- `GtoC_Data`为原始数据，所有成员类型应为`GtoC_Interface<T>`
- `GtoC_PackedData`为打包后的数据，所有成员类型应为基本数据类型

示例代码：

```cpp
struct GtoC_Data
{
    GtoC_Interface<int> x;
};

struct __packed GtoC_PackedData
{
    int x;
};
```

### 2. 编写打包/解包函数

在`BoardLinkTask.cpp`里，找到`Data Pack/Unpack Function`区域，编写打包/解包函数。

以云台->底盘为例：

- 打包函数`GtoC_Pack()`负责对`GtoC_Data`进行压缩，映射到`GtoC_PackedData`
  - 在打包函数中，`GtoC_Data`的所有成员为`Input<T>`
- 解包函数`GtoC_Unpack()`负责解析`GtoC_PackedData`，映射到`GtoC_Data`
  - 在解包函数中，`GtoC_Data`的所有成员为`Output<T>`

示例代码：

```cpp
void BoardLinkTask::GtoC_Pack(GtoC_Data& src, GtoC_PackedData& dst)
{
    // 这里src.x是Input<int>
    
    src.x.refresh();
    if (src.x != nullptr) dst.x = *src.x;
    else dst.x = -1;
}

void BoardLinkTask::GtoC_Unpack(const GtoC_PackedData& src, GtoC_Data& dst)
{
    // 这里dst.x是Output<int>
     
    dst.x = src.x;
}
```

## 关于打包

双板之间由一条CAN线连接，带宽有限。请对数据进行合理的打包压缩，以节约带宽。

常见的压缩方式包括：

- 使用一个bit表示`bool`
- 使用位域压缩整数
- 有界浮点数映射为整数

有界浮点数映射为整数 示例：

```cpp
#include "FloatPacking.h"

// 配置:
// 将[0, 360]映射为16位宽
// 参数含义: 名称, 下界, 上界, 位宽
FLOAT_PACKING_CONFIG(deg360, 0.0f, 360.0f, 16);
// 该宏会自动定义Pack_deg360()和Unpack_deg360()两个函数

// 使用示例:
float x = 90.0f; // 不可超出[0, 360]范围
uint32_t x_packed = Pack_deg360(x); // 打包，获得16位宽整数
float x_unpacked = Unpack_deg360(x_packed); // 解包，获得浮点数
```
