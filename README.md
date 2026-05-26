# make_acado_solver — 用 ACADO 自动生成 MPC 求解器

这个项目教你如何用 **ACADO Toolkit** 定义一个最优控制问题（OCP），然后自动生成**独立的 C 代码求解器**，最后在你自己的程序中调用这个求解器。

## 工作原理（必读）

ACADO 的"代码生成"功能是这个项目的核心，流程如下：

```
你写一个 .cpp                 运行这个程序
定义 OCP（动力学 + 代价） ──────────────────→ ACADO 自动生成 C 代码
(用 acado_code_generation.hpp)                (OCPexport 文件夹)
                                                  ↓
                                            这些 C 代码就是一个独立
                                            的 MPC 求解器，不依赖
                                            ACADO 运行时库
                                                  ↓
                                        你的 test/main.cpp 直接
                                        #include 这些 C 代码来调用求解器
```

**所以有两步编译：**

1. **第一步**：编译并运行 `nmpc_solver_setup.cpp` → 生成求解器 C 代码
2. **第二步**：编译 `test/` 目录（其中包含生成的求解器代码 + test/main.cpp）→ 得到可执行文件

---

## 项目文件说明

```
make_acado_solver/
├── nmpc_solver_setup.cpp       ← OCP 定义文件（你要修改的核心文件）
├── CMakeLists.txt               ← 第一步编译配置
├── cmake/FindACADO.cmake        ← 自动找 ACADO 库的脚本
├── solver/                      ← 生成物输出目录
│   ├── nmpc_solver_setup        ← 第一步编译出的可执行文件
│   └── OCPexport/               ← 运行后生成的求解器 C 代码
├── test/                        ← 使用求解器的例子
│   ├── main.cpp                 ← 调用 MPC 求解器的示例程序
│   ├── CMakeLists.txt           ← 测试程序编译配置
│   ├── solver/
│   │   ├── qpoases/             ← qpOASES QP 求解器源码
│   │   └── OCPexport/           ← 你把求解器代码复制到这里
│   └── build/
│       └── main                ← 最终可执行文件
└── README.md
```

---

## 运行步骤

### 第 0 步：前提条件

ACADO Toolkit 已经安装好，并设置了环境变量：

```bash
source /workspace/acado/build/acado_env.sh
```

每次打开新终端都需要执行这一句（或者把它加到 `~/.zshrc` 里）。

### 第 1 步：编译求解器生成器

```bash
cd /workspace/make_acado_solver
mkdir -p build
cd build
cmake ..
make
```

编译成功后，会在 `solver/` 目录下生成 `nmpc_solver_setup` 可执行文件。

### 第 2 步：运行求解器生成器

```bash
cd /workspace/make_acado_solver/solver
./nmpc_solver_setup
```

运行后会在 `solver/OCPexport/` 目录下生成以下文件：

| 文件 | 用途 |
|------|------|
| `acado_common.h` | 求解器的公共定义（状态维度、控制维度等） |
| `acado_solver.c` | 核心求解器代码 |
| `acado_integrator.c` | 积分器代码 |
| `acado_qpoases_interface.cpp` | QP 求解器接口 |
| `acado_auxiliary_functions.c` | 辅助函数 |

### 第 3 步：把求解器复制到测试目录

```bash
cp -r /workspace/make_acado_solver/solver/OCPexport/ /workspace/make_acado_solver/test/solver/
```

`test/main.cpp` 编译时会从 `test/solver/OCPexport/` 目录下找求解器的头文件和源码。

### 第 4 步：编译和运行测试

```bash
cd /workspace/make_acado_solver/test
mkdir -p build && cd build
cmake ..
make
./main
```

终端会显示每次 MPC 迭代的 KKT 值和目标值，最后输出 `Hello World` 表示运行成功。同时会在 `test/build/` 目录下生成 `pendulum_dae_nmpc_test_sim_log.txt`，记录了完整的仿真数据。

---

## 完整一条命令

如果你已经配好环境，只需要执行：

```bash
source /workspace/acado/build/acado_env.sh && \
cd /workspace/make_acado_solver/build && cmake .. && make && \
cd ../solver && ./nmpc_solver_setup && \
cp -r ./OCPexport/ ../test/solver/ && \
cd ../test/build && cmake .. && make && ./main
```

---

## 这个 MPC 求解的是什么问题？

当前 `nmpc_solver_setup.cpp` 求解的是**倒立摆推车系统**（car-on-a-cart pendulum），不是无人机。

- **状态（4 维）**：推车位置 p、推车速度 v、摆杆角度 φ、摆杆角速度 ω
- **控制（1 维）**：推车加速度 a
- **目标**：把倒立摆稳定在竖直位置（φ=0），并让推车停在某个位置
- **预测时域**：3 秒，分为 10 个控制间隔
- **控制器**：单次射击 + Gauss-Newton + RK4 积分器

### test/main.cpp 做了什么？

`test/main.cpp` 运行了 100 步实时迭代（Real-Time Iteration）的闭环仿真：

1. 初始化求解器，设置初始状态和参考轨迹
2. 每个周期：`acado_feedbackStep()` 求解 QP，得到控制量
3. `acado_preparationStep()` 为下一步做准备
4. 记录每一步的状态、控制量、KKT 值等
5. 最后输出到日志文件

关键变量说明：

| 变量 | 含义 |
|------|------|
| `acadoVariables.x0` | 当前状态（反馈值） |
| `acadoVariables.x` | 预测的状态轨迹（NX × (N+1)） |
| `acadoVariables.u` | 控制序列（NU × N） |
| `acadoVariables.y` | 参考轨迹（NY × N） |
| `acadoVariables.yN` | 终端参考 |
| `acado_getKKT()` | 获取当前 KKT 条件值 |
| `acado_getObjective()` | 获取当前目标值 |

---

## 如何改成无人机的 MPC？

修改 `nmpc_solver_setup.cpp`，把倒立摆的动力学和状态改成四旋翼的：

| 修改项 | 倒立摆 | 四旋翼 |
|--------|--------|--------|
| 状态数 | 4 维 (p, v, φ, ω) | 12 维 (x, y, z, vx, vy, vz, φ, θ, ψ, p, q, r) |
| 控制数 | 1 维 (a) | 4 维 (F, τx, τy, τz) |
| 动力学方程 | 4 行 | 12 行 |
| 约束 | −1≤a≤1, −0.5≤v≤1.5 | 0≤F≤10, −0.5≤τ≤0.5 |

修改后需要**重新从第 1 步开始**（重新生成求解器代码，再复制到 test 目录）。

---

## 常见问题

### Q: 编译时提示 `acado_code_generation.hpp` 找不到

```text
fatal error: acado_code_generation.hpp: No such file or directory
```

**原因**：没有 source acado_env.sh。执行：

```bash
source /workspace/acado/build/acado_env.sh
# 然后重新编译
cd /workspace/make_acado_solver/build
cmake ..
make
```

### Q: cmake 时报 `Could not find ACADO toolkit`

**原因**：环境变量 `ACADO_ENV_INCLUDE_DIRS` 等没有设置。确认已执行 `source /workspace/acado/build/acado_env.sh`

### Q: 修改了 `nmpc_solver_setup.cpp` 后需要重新做什么？

```bash
# 1. 重新编译求解器生成器
cd /workspace/make_acado_solver/build && make

# 2. 重新运行生成器
cd ../solver && ./nmpc_solver_setup

# 3. 删除旧的并复制新的求解器代码
rm -rf ../test/solver/OCPexport
cp -r ./OCPexport/ ../test/solver/

# 4. 重新编译并运行测试
cd ../test/build && make && ./main
```

### Q: test 编译时找不到 `acado_qpoases_interface.cpp`

**原因**：忘记把 OCPexport 复制到 test 目录下。执行：

```bash
cp -r /workspace/make_acado_solver/solver/OCPexport/ /workspace/make_acado_solver/test/solver/
```

### Q: `acado_code_generation.hpp` 和 `acado_toolkit.hpp` 有什么区别？

- `acado_toolkit.hpp`：**在线求解用**，直接调用 `OptimizationAlgorithm` 求解，不需要生成代码
- `acado_code_generation.hpp`：**代码生成用**，通过 `OCPexport` 生成独立的 C 代码求解器

前者链接 `libacado_toolkit_s.so`，后者用于嵌入式/实时不依赖 ACADO 库的场景。
