# Predictor 与 Solver 联调说明

## 1. 本次修改目标

本次修改主要完成 `Solver` 到 `Predictor` 的最小联调接口。

核心数据流为：

```cpp
Solver::Armor::pos
        ↓
Target::armor.position
        ↓
Predictor::update(target, dt)
```

其中：

```cpp
target.armor.position = armor.pos;
```

`armor.pos` 表示 Solver 解算出的世界坐标，单位为 m。Predictor 不直接依赖完整的 Solver 内部逻辑，而是通过一个适配函数把 `Armor` 转换成 `Target`，再送入预测模块。

---

## 2. 新增 / 修改文件

### 新增文件

```text
solver_predictor_adapter.hpp
test_solver_predictor.cpp
```

### 修改文件

```text
predictor.hpp
predictor.cpp
types.hpp
solver.hpp
solver.cpp
CMakeLists.txt
```

---

## 3. 主要接口说明

### 3.1 `solver_predictor_adapter.hpp`

该文件用于把 Solver 输出的 `Armor` 转换为 Predictor 所需的 `Target`。

核心函数：

```cpp
Target makeTargetFromArmor(const Armor& armor);
```

核心映射关系：

| Solver 字段         | Predictor 字段            | 说明      |
| ----------------- | ----------------------- | ------- |
| `armor.pos`       | `target.armor.position` | 世界坐标    |
| `armor.yaw`       | `target.armor.yaw`      | 装甲板 yaw |
| `armor.timestamp` | `target.last_seen`      | 时间戳     |
| `armor.id`        | `target.track_id`       | 目标编号    |
| `armor.is_ok`     | `target.state`          | 目标有效性   |

目前最关键的接入语句是：

```cpp
target.armor.position = armor.pos;
```

---

## 4. 当前 include 方式

为了避免依赖个人本地路径，当前新增代码均使用项目内相对路径：

```cpp
#include "types.hpp"
#include "solver.hpp"
#include "predictor.hpp"
#include "solver_predictor_adapter.hpp"
```

新增代码中不使用以下路径：

```cpp
#include "solve/types.hpp"
#include "detection/types.hpp"
#include "common/config.hpp"
```

因此，代码不依赖个人电脑上的 VSCode includePath 配置。

---

## 5. CMake 修改建议

当前 `solve` 模块建议使用以下配置：

```cmake
add_library(solve
    solver.cpp
    tracker.cpp
    predictor.cpp
    planner.cpp
    extrinsics.cpp
)

target_include_directories(solve PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(solve PUBLIC
    common
    io
    detection
    Eigen3::Eigen
    ${OpenCV_LIBS}
)

target_compile_features(solve PUBLIC cxx_std_17)

add_executable(test_solver_predictor
    test_solver_predictor.cpp
)

target_link_libraries(test_solver_predictor PRIVATE
    solve
)

target_compile_features(test_solver_predictor PRIVATE cxx_std_17)
```

如果上层 CMake 中尚未查找 Eigen 和 OpenCV，需要确保有：

```cmake
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
```

---

## 6. 测试文件说明

`test_solver_predictor.cpp` 是 Solver-Predictor 联调用的最小测试文件。

当前测试逻辑可以先不依赖真实识别输入，而是手动构造一个 `Armor`：

```cpp
Armor armor;
armor.pos = Eigen::Vector3d(1.0, 2.0, 3.0);
armor.yaw = 0.0f;
armor.timestamp = std::chrono::steady_clock::now();
armor.id = 1;
armor.is_ok = true;
```

然后转换为 `Target`：

```cpp
Target target = makeTargetFromArmor(armor);
```

再送入 Predictor：

```cpp
if (!predictor.initialized()) {
    predictor.init(target);
}

TargetState state = predictor.update(target, 0.02);
```

这样可以先验证 Predictor 的输入输出链路，不受真实检测角点和 PnP 解算影响。

---

## 7. 当前 VSCode 红线说明

当前 VSCode 中可能仍然会显示以下头文件红线：

```cpp
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>
```

这类红线属于 VSCode IntelliSense 没有拿到 Eigen / OpenCV includePath，不代表项目 CMake 一定编译失败。

真正编译应以 CMake 为准：

```bash
cmake -S . -B build
cmake --build build
```

只要 CMake 中正确配置了：

```cmake
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
```

并正确链接：

```cmake
Eigen3::Eigen
${OpenCV_LIBS}
```

即可解决外部库包含问题。

---

## 8. 当前 Predictor 配置说明

如果 `predictor.cpp` 中保留了如下代码：

```cpp
Config cfg(config_path);
auto node = cfg.get_node("predictor");
```

则需要确保项目中存在：

```cpp
#include "common/config.hpp"
```

并且 `solve` 模块链接了 `common`。

如果当前分支中没有 `common/config.hpp`，建议暂时把 Predictor 参数写为默认值，例如：

```cpp
Impl(const std::string& config_path) {
    (void)config_path;

    process_noise_ = 1e-2;
    measurement_noise_ = 1e-1;
    predict_delay_ = 0.1;

    initialized_ = false;

    x_ = Eigen::VectorXd::Zero(7);
    P_ = Eigen::MatrixXd::Identity(7, 7);
}
```

这样可以先保证 Predictor 模块独立编译和联调。

---

## 9. 后续需要确认的问题

1. `armor.pos` 已约定为世界坐标，Predictor 当前按世界坐标进行滤波和预测。
2. 当前 `Solver::solve(Armor& armor)` 如果仍为 `void`，则无法显式判断 PnP 是否失败。后续建议改为：

```cpp
bool solve(Armor& armor) const;
```

失败时 Predictor 可以跳过观测更新，或执行纯预测逻辑。
3. 当前测试文件只验证单目标链路，暂不处理多装甲板、多目标匹配和主链路替换。
4. 当前 Predictor 只作为 Solver-Predictor 联调模块，不直接替换原主链路中的 Tracker/EKF 职责。

---

## 10. 总结

本次接入的核心目标是打通：

```text
Solver 世界坐标输出 -> Target 数据结构 -> Predictor 状态预测
```

核心语句为：

```cpp
target.armor.position = armor.pos;
```

该方式避免 Predictor 直接绑定完整 Solver 内部结构，后续如果 Solver 的解算实现变化，只要 `armor.pos` 仍表示世界坐标，Predictor 侧接口就不需要大改。
