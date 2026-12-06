
你的开发环境已经明确了：

- **操作系统：Windows + WSL2**
    
- **GPU：NVIDIA GeForce RTX 5060 Laptop GPU**
    
- **模型训练环境：WSL2 Ubuntu**
    
- **主要框架：PyTorch + Ultralytics YOLO11**

- **图像处理：OpenCV**
    
- **最终部署平台：树莓派5**
    
这意味着我们应该采用一套专门针对 NVIDIA GPU 和 WSL2 的开发方案，而不是前面介绍的普通 Windows Python 安装方式。

推荐架构

**Windows 11 主系统**

负责管理硬件、NVIDIA驱动和WSL2

**WSL2 + Ubuntu 26.04 LTS**

Linux开发环境、终端、文件管理

**Python 3.11 + PyTorch CUDA**

调用RTX 5060 Laptop GPU

**Ultralytics YOLO11 + OpenCV**

象棋数据集训练、模型验证、视觉算法开发

**模型导出 → 树莓派5**

NCNN / ONNX等部署方案

这里有一个重要区别：

**NVIDIA显卡驱动安装在Windows主系统中，PyTorch和CUDA运行时依赖安装在WSL2的Ubuntu环境中。**

不要在WSL2里面再安装一套Linux NVIDIA显卡驱动，也不要把Windows和WSL2的Python环境混在一起。

# **一、第一步：检查WSL2环境**

先打开Windows PowerShell，不要进入Ubuntu终端。

输入：

```
wsl --status
```

然后：

```
wsl -l -v
```

你应该能看到类似：

```
NAME            STATE           VERSION
Ubuntu-26.04    Running         2
```

重点检查：

- Ubuntu是否已经安装。
    
- VERSION是否为2。
    
- 默认发行版是否为你准备训练模型的Ubuntu。
    

如果版本是1，需要转换为WSL2：

```
wsl --set-version Ubuntu-26.04 2
```

如果还没有安装Ubuntu，可以执行：

```
wsl --install -d Ubuntu-26.04
```

安装完成后，启动Ubuntu并设置Linux用户名和密码。

## **1.1 更新Ubuntu**

进入Ubuntu终端，执行：

```
sudo apt update
sudo apt upgrade -y
```

安装一些基础开发工具：

```
sudo apt install -y \
    build-essential \
    git \
    wget \
    curl \
    unzip \
    pkg-config \
    cmake \
    htop
```

这些工具分别用于编译程序、管理代码、下载文件和查看系统资源。

## **1.2 检查Ubuntu版本**

```
lsb_release -a
```

建议使用Ubuntu 26.04 LTS（本项目以此版本为准）。若你已装 24.04 或 22.04，不必重装，只需把下文包名与 python 版本按实际调整。

如果你已经使用其他版本，不需要为了本项目立刻重装系统，只要确认相关软件兼容即可。

# **二、第二步：配置RTX 5060 Laptop GPU**

这是整个环境配置中最重要的一步。

你的RTX 5060 Laptop属于NVIDIA Blackwell架构，属于较新的GPU，因此不能随便使用网上旧教程中的CUDA和PyTorch安装组合。

## **2.1 Windows安装NVIDIA驱动**

在Windows中安装支持WSL CUDA的最新NVIDIA驱动。

官方下载：

[NVIDIA官方显卡驱动下载](https://www.nvidia.com/en-us/drivers/?utm_source=chatgpt.com)

建议安装适合你电脑的Game Ready Driver或Studio Driver。

注意：WSL使用的是Windows主机提供的GPU驱动接口，不需要在Ubuntu内部重复安装Linux显卡驱动。

## **2.2 在Windows检查显卡**

打开Windows PowerShell：

```
nvidia-smi
```

正常情况下，可以看到类似：

```
NVIDIA GeForce RTX 5060 Laptop GPU

Driver Version: xxx
CUDA Version: xx.x

Memory-Usage
GPU-Util
```

这里的CUDA Version是驱动支持的CUDA版本上限信息，不等于你已经安装了对应版本的CUDA Toolkit。

## **2.3 在WSL2检查显卡**

进入Ubuntu，执行：

```
nvidia-smi
```

如果也能显示：

```
NVIDIA GeForce RTX 5060 Laptop GPU
```

说明WSL2已经能够访问Windows主机的NVIDIA GPU。

关键验收点

必须先确保这一条命令在WSL2中正常运行，再继续安装PyTorch。

如果Windows能看到显卡，而WSL2看不到，先检查WSL版本和Windows NVIDIA驱动，不要急着安装CUDA。

## **三、第三步：配置WSL2的Python开发环境**

接下来所有命令都在Ubuntu终端执行。

### **3.1 安装基础依赖**

```
sudo apt update
sudo apt upgrade -y

sudo apt install -y \
    python3 \
    python3-pip \
    python3-venv \
    python3-dev \
    build-essential \
    git \
    wget \
    curl \
    unzip \
    cmake \
    pkg-config \
    htop
```

检查Python版本：

```
python3 --version
```

建议使用Python 3.11（PyTorch / ultralytics 生态在 3.11 上最稳）。

26.04 的系统默认 python3 版本已经高于 3.11，`apt` 源里通常不再提供 `python3.11` 包，所以下面两种方式任选其一，**不要替换系统自带的 python3**：

方式一：deadsnakes 源（装完可直接用 `python3.11 -m venv`）

```
sudo apt install -y software-properties-common
sudo add-apt-repository -y ppa:deadsnakes/ppa
sudo apt update
sudo apt install -y python3.11 python3.11-venv python3.11-dev
```

方式二：pyenv（不依赖发行版源，最省心）

```
curl https://pyenv.run | bash
# 按提示把 pyenv 初始化写进 ~/.bashrc 后重开终端
pyenv install 3.11.9
pyenv global 3.11.9
```

装好确认：

```
python3.11 --version
```

### **3.2 创建项目目录**

这里建议直接在WSL2的Linux文件系统中存放项目。

例如：

```
mkdir -p ~/projects/ChessCar
cd ~/projects/ChessCar
```

为什么不建议放在Windows的D盘？

WSL2访问Linux自己的文件系统通常更适合大量小文件的读取和写入。YOLO训练时需要频繁读取图片，如果数据集放在 `/mnt/c` 或 `/mnt/d`，可能产生额外文件访问开销。

所以建议：

```
/home/你的用户名/projects/ChessCar
```

而不是：

```
/mnt/d/ChessCar
```

### **3.3 创建Python虚拟环境**

执行：

```
python3.11 -m venv .venv
```

激活：

```
source .venv/bin/activate
```

成功后，你会看到终端前面出现：

```
(.venv)
```

然后升级pip：

```
python -m pip install --upgrade pip setuptools wheel
```

检查：

```
which python
```

应该显示类似：

```
/home/你的用户名/projects/ChessCar/.venv/bin/python
```

这说明你已经进入项目自己的Python环境。

**以后安装PyTorch、OpenCV、YOLO11，都在这个虚拟环境里面进行。**

# **四、第四步：安装PyTorch CUDA版本**

RTX 5060核心配置

这是最需要注意的地方。

你的RTX 5060 Laptop属于Blackwell架构，建议选择支持Blackwell的较新PyTorch CUDA构建。

我建议优先采用：

- Python：3.11
    
- PyTorch：官方Stable版本
    
- CUDA运行时：优先选择CUDA 12.8或官方安装选择器提供的更新兼容版本
    
- GPU：RTX 5060 Laptop
    

### **4.1 为什么不需要先安装完整CUDA Toolkit？**

这里有三个容易混淆的概念：

|名称|作用|现在是否需要|
|---|---|---|
|NVIDIA Driver|让系统能够驱动显卡|Windows安装|
|CUDA Runtime|让PyTorch调用GPU计算|随PyTorch CUDA包提供|
|CUDA Toolkit|提供nvcc、开发头文件等工具|初期通常不需要|

对于YOLO11常规训练，安装带CUDA支持的PyTorch即可。

也就是说，**不要为了运行YOLO11而先在Ubuntu中安装一整套CUDA Toolkit。**

只有后期需要编译自定义CUDA算子或其他CUDA程序时，才考虑单独安装Toolkit。

NVIDIA官方也明确要求WSL使用Windows提供的GPU驱动，不要在WSL中安装Linux显卡驱动。

CUDA on WSL 13.5 documentation+1

### **4.2 安装PyTorch**

打开：

[PyTorch官方安装选择器](https://pytorch.org/get-started/locally/?utm_source=chatgpt.com)

选择以下选项：

|选项|选择|
|---|---|
|PyTorch Build|Stable|
|Your OS|Linux|
|Package|Pip|
|Language|Python|
|Compute Platform|CUDA 12.8或更新的兼容CUDA版本|

复制网页生成的安装命令，在WSL虚拟环境中执行。

例如，如果官方选择器提供CUDA 12.8版本，命令形式为：

```
python -m pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu128
```

这里的 `cu128` 表示CUDA 12.8构建。

不要同时安装CPU版和CUDA版，也不要在没有必要的情况下反复更换PyTorch版本。

PyTorch官方安装页面会根据当前Stable版本和可用CUDA构建更新命令，因此以实际选择器生成的命令为准。

PyTorch+1

### **4.3 测试PyTorch是否调用RTX 5060**

在项目目录创建：

```
nano test_gpu.py
```

输入：

```

import torch

print("PyTorch版本:", torch.__version__)
print("CUDA是否可用:", torch.cuda.is_available())

if torch.cuda.is_available():

    print("CUDA运行时版本:", torch.version.cuda)

    print("GPU型号:",
          torch.cuda.get_device_name(0))

    print("GPU计算能力:",
          torch.cuda.get_device_capability(0))

    print("GPU显存:",
          round(
              torch.cuda.get_device_properties(0).total_memory
              / 1024**3, 2
          ), "GB")

    # 创建GPU张量
    a = torch.randn(3000, 3000, device="cuda")
    b = torch.randn(3000, 3000, device="cuda")

    # GPU矩阵运算
    c = torch.matmul(a, b)

    torch.cuda.synchronize()

    print("GPU矩阵运算成功")
    print("结果设备:", c.device)

else:
    print("没有检测到CUDA GPU，请检查驱动和PyTorch安装")
```

保存后执行：

```
python test_gpu.py
```

理想情况下会输出：

```
CUDA是否可用: True
GPU型号: NVIDIA GeForce RTX 5060 Laptop GPU
GPU计算能力: (12, 0)
GPU矩阵运算成功
结果设备: cuda:0
```

计算能力 `(12, 0)` 是Blackwell架构的关键验证信息。

通过标准

必须满足：

1. `torch.cuda.is_available()` 为 True。
    
2. GPU型号正确。
    
3. GPU矩阵运算成功。
    
4. 结果设备为 `cuda:0`。
    

如果这里通过，你的WSL2已经成功调用RTX 5060进行深度学习计算。

### **4.4 观察GPU使用情况**

另开一个Ubuntu终端：

```
watch -n 1 nvidia-smi
```

运行GPU测试程序时，可以观察：

- GPU利用率。
    
- 显存占用。
    
- GPU温度。
    
- 功耗。
    

这对于以后判断YOLO训练是否真正使用GPU非常重要。

# **五、第五步：安装YOLO11和OpenCV**

这里按照依赖顺序安装，先安装PyTorch，再安装Ultralytics。

### **5.1 安装Ultralytics**

确保虚拟环境处于激活状态：

```
python -m pip install -U ultralytics
```

官方推荐使用pip安装，Ultralytics会安装相应的Python依赖。

docs.ultralytics.com

检查版本：

```
yolo version
```

注意：安装的是Ultralytics框架，具体使用YOLO11还是其他模型，由后续加载的模型权重决定。

### **5.2 安装OpenCV**

```
python -m pip install opencv-python
```

再安装其他常用库：

```
python -m pip install numpy matplotlib pandas pyyaml pillow tqdm
```

这些库分别用于：

|软件包|项目用途|
|---|---|
|OpenCV|摄像头采集、图像处理、标定|
|NumPy|坐标和矩阵运算|
|Matplotlib|图像展示、训练曲线|
|Pandas|实验数据分析|
|PyYAML|读取YOLO数据集配置|
|Pillow|图片读取和处理|
|tqdm|显示任务进度|

检查安装情况：

```
python -m pip list
```

# **六、第六步：配置VS Code连接WSL2**

我建议你使用Windows版VS Code，但让它连接WSL2里的Ubuntu进行开发。

这样你可以在Windows桌面写代码，同时实际运行环境始终是Linux。

### **6.1 安装VS Code**

[VS Code官方下载](https://code.visualstudio.com/?utm_source=chatgpt.com)

安装后，在扩展商店安装：

- **WSL**（Microsoft）
    
- **Python**（Microsoft）
    
- **Pylance**（Microsoft）
    

[Windows上のVS CodeでRemote-WSLを使い。WSL2のUbuntu 20.04へアクセスする。](https://images.openai.com/static-rsc-4/uoq899t3bGHtqohvDoldsxyTM1fQi2I1ATAdXKmFNXP921kih3Yt74x3Pyfkf7mOBzRQloraxTmY79L2-J3sfTn9ZBBBTkPqWsSarfzkWJyBLxscLe1SUT0dg17P8uY-SWKZAjkutEHf-i7fLyRIgYHENlsJ7WxYQ0tEG1Y1RwI?purpose=inline)

[zenn.dev](https://zenn.dev/s_ryuuki/articles/4b9631674adea4?utm_source=chatgpt.com)

### **6.2 从WSL启动VS Code**

在Ubuntu终端进入项目：

```
cd ~/projects/ChessCar
```

执行：

```
code .
```

VS Code会自动连接WSL。

左下角应该出现类似：

```
WSL: Ubuntu-26.04
```

这表示当前VS Code正在使用Ubuntu环境。

### **6.3 选择Python解释器**

按下：

`Ctrl + Shift + P`

搜索：

```
Python: Select Interpreter
```

选择：

```
/home/你的用户名/projects/ChessCar/.venv/bin/python
```

这一步非常重要。

否则可能出现这样的情况：

终端使用WSL的Python，VS Code运行程序却使用Windows的Python。

两套环境不一致，就会出现明明安装了OpenCV，运行程序却提示找不到cv2的问题。

# **七、第七步：建立象棋视觉算法项目目录**

在WSL的项目根目录下执行：

```
mkdir -p camera
mkdir -p dataset/images/{train,val,test}
mkdir -p dataset/labels/{train,val,test}
mkdir -p models/pretrained
mkdir -p models/trained
mkdir -p scripts
mkdir -p calibration
mkdir -p results
mkdir -p logs
```

最终目录结构：

```
ChessCar/
│
├── .venv/
│
├── camera/
│   ├── camera_test.py
│   └── dual_camera_test.py
│
├── dataset/
│   ├── images/
│   │   ├── train/
│   │   ├── val/
│   │   └── test/
│   │
│   ├── labels/
│   │   ├── train/
│   │   ├── val/
│   │   └── test/
│   │
│   └── chess14.yaml
│
├── models/
│   ├── pretrained/
│   └── trained/
│
├── scripts/
│   ├── test_gpu.py
│   ├── test_yolo.py
│   └── test_environment.py
│
├── calibration/
├── results/
├── logs/
└── requirements.txt
```

以后你的14类别象棋数据集、训练权重、测试结果和相机标定参数都放在这个项目中。

# **八、第八步：正式测试YOLO11 + RTX 5060**

现在进行第一次真正的GPU目标检测实验。

### **8.1 下载YOLO11n预训练权重**

执行：

```
cd ~/projects/ChessCar
```

确保虚拟环境激活。

创建测试程序：

`scripts/test_yolo.py`

```

import torch
from ultralytics import YOLO

# 确认GPU
assert torch.cuda.is_available(), "CUDA不可用"

print("GPU:", torch.cuda.get_device_name(0))

# 加载YOLO11n
model = YOLO("yolo11n.pt")

# 使用GPU进行推理
results = model.predict(
    source="https://ultralytics.com/images/bus.jpg",
    imgsz=640,
    conf=0.25,
    device=0,
    save=True
)

# 输出检测信息
for result in results:

    print("检测数量:", len(result.boxes))

    for box in result.boxes:

        print(
            "类别ID:", int(box.cls[0]),
            "置信度:", round(float(box.conf[0]), 3)
        )

print("YOLO11 GPU测试成功")
```

运行：

```
python scripts/test_yolo.py
```

首次运行会自动下载YOLO11n权重和测试图片，需要网络连接。

如果程序正常运行，并输出检测结果和保存的图片，说明你的YOLO11已经成功运行。

### **8.2 测试GPU训练**

仅仅推理成功还不够，你最终需要训练自己的14类别模型。

所以建议再进行一次小规模训练测试。

执行：

```
yolo detect train \
    model=yolo11n.pt \
    data=coco8.yaml \
    epochs=2 \
    imgsz=640 \
    batch=8 \
    device=0 \
    workers=2
```

这是一个短时间的训练环境测试，不是最终象棋模型训练。

重点检查：

- 能否成功加载预训练权重。
    
- 能否加载数据集。
    
- 能否使用GPU进行训练。
    
- 是否正常输出训练损失。
    
- 是否能够保存训练结果。
    

如果显存不足，可以将 `batch=8` 改为 `batch=4` 或 `batch=2`。

通过标准

你应该看到训练日志中有GPU型号，并且能够正常完成两个Epoch。

# **九、第九步：配置CVAT数据标注环境**

你们需要使用CVAT对14种象棋棋子进行标注。

我建议训练和标注分开：

- WSL2：Python、PyTorch、YOLO训练。
    
- Windows浏览器：CVAT数据标注界面。
    

这样不需要一开始就为CVAT安装复杂的Linux图形环境。

打开：

[CVAT在线标注平台](https://app.cvat.ai/?utm_source=chatgpt.com)

建立项目：

`ChessCar_Dataset`

创建14个标签：

|ID|标签|
|---|---|
|0|red_shuai|
|1|red_che|
|2|red_ma|
|3|red_pao|
|4|red_xiang|
|5|red_shi|
|6|red_bing|
|7|black_jiang|
|8|black_che|
|9|black_ma|
|10|black_pao|
|11|black_xiang|
|12|black_shi|
|13|black_zu|

标注完成后导出YOLO格式，整理进前面建立的 `dataset` 目录。

# **十、第十步：关于WSL2摄像头的特别提醒**

这个问题需要提前注意。

你最终使用的是两个USB摄像头，但WSL2并不保证能够像普通Ubuntu桌面系统那样直接读取Windows的USB摄像头。

所以：

1. PC训练数据集可以先通过Windows采集图片。
    
2. 把图片保存到WSL项目目录。
    
3. 后期使用USB/IP等方式，将USB摄像头设备接入WSL测试。
    
4. 最终还需要在树莓派5上单独测试双摄像头采集。
    

如果后续想在WSL直接读取USB摄像头，可以参考：

[Microsoft官方WSL USB设备连接指南](https://learn.microsoft.com/en-us/windows/wsl/connect-usb?utm_source=chatgpt.com)

另外，WSL中的OpenCV图像窗口可能受到GUI环境影响。前期建议优先使用：

```
cv2.imwrite("test.jpg", frame)
```

保存图像进行检查，而不是一开始就依赖：

```
cv2.imshow()
```

# **十一、最终环境配置验收清单**

以下是你的实际开发环境验收标准。

**环境验收进度**

# **0****/****14**

**WSL2**

Ubuntu运行在WSL2，而不是WSL1

**NVIDIA驱动**

Windows中nvidia-smi正常

**GPU映射**

Ubuntu中nvidia-smi正常

**Python**

Python 3.11可正常运行

**虚拟环境**

成功激活项目.venv

**PyTorch**

能够导入torch

**CUDA**

torch.cuda.is_available()为True

**GPU计算**

RTX 5060成功执行矩阵运算

**OpenCV**

能够导入cv2

**Ultralytics**

能够加载YOLO11n.pt

**GPU推理**

YOLO11使用device=0正常检测

**GPU训练**

COCO8完成两个Epoch

**CVAT**

能够完成YOLO格式数据标注和导出

**项目目录**

完成ChessCar项目目录结构

## **十二、建议保存的环境配置文件**

完成配置后，执行：

```
python -m pip freeze > requirements.txt
```

这样可以记录当前环境的软件包版本。

另外建议记录：

```
nvidia-smi > logs/gpu_info.txt
```

```
python --version > logs/python_info.txt
```

```
python -c "import torch; print(torch.__version__); print(torch.version.cuda)" > logs/torch_info.txt
```

以后更换电脑、重建环境或者团队成员共同开发时，可以快速核对版本。

### **12.1 训练侧（WSL2）：锁死到 requirements.lock**

`pip freeze > requirements.txt` 只记录了“当时装了什么”，没记录“为什么是这个版本”。团队里两个人各自装，十有八九跑出不同结果。改成：

```
python -m pip freeze > requirements.lock.txt
git add requirements.lock.txt
```

以后重建环境一律 `pip install -r requirements.lock.txt`，不要再用 `pip install ultralytics` 这种不指定版本的写法。下面四个包的版本必须写在 lock 文件里并且全员一致，它们是结果差异的主要来源：

| 包 | 为什么要锁 | 说明 |
| --- | --- | --- |
| torch / torchvision | 影响训练数值与 cu 版本匹配 | 与 CUDA 12.8 对应，不要单独升级 |
| ultralytics | 默认超参与数据增强会随版本变 | 训练脚本里显式写死参数，不依赖默认值 |
| opencv-python | 插值、色彩空间转换实现有差异 | 训练与部署尽量同大版本 |
| numpy | ABI 不兼容会让 wheel 直接崩 | 2.x 与 1.x 不可混用 |

**注意：WSL2 里这份 lock 只用于训练。** 里面的 torch 是 CUDA 版 x86_64 wheel，拷到树莓派上装不了也用不了，板端要单独维护一份（见 12.2）。

### **12.2 板端（树莓派5）：单独一份 requirements.lock.pi**

树莓派上跑的是推理，不是训练。**不要 `pip install ultralytics`**，那会把整套训练依赖（torch、matplotlib、pandas）拖进 4 GB 内存里。板端只需要推理运行时：

```
# requirements.lock.pi（版本号为示例，装完用 pip freeze 回填实际版本）
numpy==1.26.4
opencv-python-headless==4.10.0.84
onnxruntime==1.20.1          # 或 ncnn / tflite-runtime，二选一，不要都装
pyserial==3.5
PyYAML==6.0.2
```

三条纪律：

1. **只装 headless 版 OpenCV**，带 GUI 的版本会拉进一堆 X11 依赖，还占内存。
2. **推理后端只选一个**（onnxruntime 或 ncnn），两个都装会互相覆盖算子实现，出问题极难查。
3. 板端 lock 文件与训练侧 lock 文件分开提交，文件名不同，README 里写清楚哪个装在哪。

### **12.3 运行时固化：绑核、关服务、固定设备号**

树莓派5 是四核，默认调度会把相机采集、YOLO 推理、串口收发撒在四个核上互相抢，20 Hz 上报会抖。计划里按下面固定：

| 项 | 做法 | 目的 |
| --- | --- | --- |
| 视觉主进程绑核 | `taskset -c 0-2 python3 main.py` | 采集 + 推理占 3 核，留 1 核给通信 |
| 通信线程绑核 | 线程内 `os.sched_setaffinity(0, {3})` | 20 Hz 上报不被推理阻塞 |
| CPU 调频 | `sudo cpufreq-set -g performance`（或写 `/sys/devices/system/cpu/cpufreq/policy0/scaling_governor`） | 避免推理中途降频导致 FPS 抖动 |
| 关无关服务 | `sudo systemctl disable bluetooth hciuart cups avahi-daemon` | 省内存、省中断 |
| 禁用 swap 到 SD 卡 | `sudo dphys-swapfile swapoff && sudo systemctl disable dphys-swapfile` | SD 卡随机写会拖死整机 |
| 相机设备号固定 | udev 规则按 `by-path` 绑定 `video0`/`video1` | 否则插拔后前后相机互换 |
| 温度监控 | `vcgencmd measure_temp` 每 5 s 一次，>80 ℃ 触发降级 | 对应失败表 B-F12 |

**为什么必须绑核：** 4 GB 内存的板子上，Python 的 GIL + 内核调度会让“平均 6 FPS”变成“有时 9 FPS、有时 2 FPS”。决策层按固定周期算路径，抖动比低帧率更致命。绑核不能提高平均帧率，但能把抖动压下来。

### **12.4 上板前的版本核对**

每次把模型从 PC 拷到树莓派，按这张表核一遍，任何一项不一致都不要上板跑：

| 检查项 | 命令 | 期望 |
| --- | --- | --- |
| 板端 lock 未变 | `pip freeze -r requirements.lock.pi` | 无 "not installed" |
| 推理后端版本 | `python3 -c "import onnxruntime; print(onnxruntime.__version__)"` | 与 lock 一致 |
| 模型输入尺寸 | 读 `config/config.yaml` 的 `model.input_size` | 与导出 onnx 时一致 |
| 类别数 | `model.num_classes` | 14 |
| 相机 SN | `config.camera.*.sn` 与标定文件 `camera_sn` | 完全一致 |
| 帧率基线 | 跑 60 s 记录平均/最差 FPS | 平均 ≥5、最差 ≥3 |

# **十三、你的最终软件配置建议**

|模块|推荐配置|
|---|---|
|主操作系统|Windows 11|
|Linux环境|WSL2 Ubuntu 26.04|
|GPU|RTX 5060 Laptop|
|Python|3.11|
|虚拟环境|venv|
|深度学习框架|PyTorch Stable CUDA版|
|CUDA运行时|PyTorch配套CUDA构建|
|目标检测|YOLO11n|
|图像处理|OpenCV|
|数值运算|NumPy|
|数据标注|CVAT|
|代码编辑|VS Code Remote WSL|
|版本管理|Git|

**先只装最小集。** 完整 CUDA Toolkit、TensorRT、Docker、ROS2 不参与 YOLO11 训练与导出，装在环境里只会增加冲突面。

## **十四、现在先做这三件事**

不要一次性安装所有东西。按照下面的顺序推进：

1. 在Windows运行 `nvidia-smi`，确认RTX 5060驱动正常。
    
2. 在Ubuntu运行 `nvidia-smi`，确认WSL2能够访问GPU。
    
3. 在WSL2创建Python 3.11虚拟环境，安装PyTorch CUDA版，运行 `test_gpu.py`。
    

只要第三步通过，就完成了最重要的GPU训练环境配置。

**官方参考资料：**

- [NVIDIA CUDA on WSL官方指南](https://docs.nvidia.com/cuda/wsl-user-guide/index.html?utm_source=chatgpt.com)
    
- [PyTorch官方安装指南](https://pytorch.org/get-started/locally/?utm_source=chatgpt.com)
    
- [YOLO11官方模型文档](https://docs.ultralytics.com/zh/models/yolo11/?utm_source=chatgpt.com)
    
- [YOLO模型训练文档](https://docs.ultralytics.com/modes/train/?utm_source=chatgpt.com)
    

下一阶段就是建立象棋数据集，采集不同角度、不同距离、不同光照下的棋子图片，然后训练你们自己的14类别YOLO11模型。