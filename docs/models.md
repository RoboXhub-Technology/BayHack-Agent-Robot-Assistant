# AGX Orin 64GB 的模型选择

## 优先试 8B，再用相同图片比较

需要模型直接看图、理解中文目标、定位物体并给出可解析的观察结果，先选 **Qwen3-VL-8B-Instruct**。Qwen3-VL 支持视觉定位和空间关系理解。普通 Qwen3-8B 需另配视觉模块。短 JSON 任务先选 Instruct，减少不必要的输出。首轮采用官方 Q4_K_M 语言权重与 F16 视觉投影，降低下载量，并保留较高的视觉编码精度。

| 本项目配置 | 语言 GGUF | F16 视觉 GGUF | 合计 | 适合的测试 |
| --- | ---: | ---: | ---: | --- |
| [4b-q4](https://huggingface.co/Qwen/Qwen3-VL-4B-Instruct-GGUF/tree/1cd86afb9a95c410a6038ab3b40d8b578c892266) | 2.50 GB | 0.84 GB | 3.33 GB | 延迟优先，或视觉与其他服务共载时 |
| [8b-q4](https://huggingface.co/Qwen/Qwen3-VL-8B-Instruct-GGUF/tree/f982a07559d4a2f6c8744d840bf6fccab30eea96) | 5.03 GB | 1.16 GB | 6.19 GB | 默认基线，图片问答和单物体定位 |
| [8b-q8](https://huggingface.co/Qwen/Qwen3-VL-8B-Instruct-GGUF/tree/f982a07559d4a2f6c8744d840bf6fccab30eea96) | 8.71 GB | 1.16 GB | 9.87 GB | 相近物品混淆时对比语言量化精度 |
| [30b-a3b-q4](https://huggingface.co/Qwen/Qwen3-VL-30B-A3B-Instruct-GGUF/tree/f54435e6cc31258f04b0969105c3f6badb197931) | 18.56 GB | 1.08 GB | 19.64 GB | MoE 候选，实测专家路由下的速度和识别质量 |
| [32b-q4](https://huggingface.co/Qwen/Qwen3-VL-32B-Instruct-GGUF/tree/e3e1fe0c76de7ee58ea65db420c643adfe2e457c) | 19.76 GB | 1.20 GB | 20.96 GB | 较复杂场景的质量对照，稠密解码带宽压力大 |

按实际文件字节数分别四舍五入，1 GB = 10⁹ 字节。两个 8B 方案共享一个视觉文件。30B-A3B 的每词激活参数较少，仍须为整套专家权重留出空间。切换时使用同一配置名同步选择匹配的两份 GGUF。用 `python3 -m bayhack.weights list` 查看。

## NVIDIA 实测提供了什么参考

[NVIDIA Jetson Orin 技术规格](https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/)列出常规 AGX Orin 64GB 的 64GB、256 位 LPDDR5、204.8 GB/s 峰值带宽、最高 275 TOPS、15 至 60 W 功耗范围。工业版和其他内存版本规格有差异。CPU、GPU、相机缓冲和系统共享内存。TOPS 不能直接换算成解码速度。

[NVIDIA TensorRT Edge-LLM 性能表](https://nvidia.github.io/TensorRT-Edge-LLM/0.10.1/user_guide/performance/performance-benchmarks.html) 中的 **v0.10.0 Runtime Performance Dashboard → Jetson AGX Orin (64GB)**，环境为 JetPack 7.2、CUDA 13.2、TensorRT 10.16。以下均为 VLM、Vanilla、单并发、INT4 AWQ / FP16，视觉约 265 tokens。

| 模型 | 预填充长度 | 预填充时间 | 视觉编码时间 | 生成速度 | 报告的 GPU 内存 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Qwen3-VL-4B-Instruct | 292 | 105.7 ms | 36.5 ms | 54.7 tok/s | 6,076 MB |
| Qwen3-VL-8B-Instruct | 292 | 178.3 ms | 53.0 ms | 32.1 tok/s | 9,004 MB |
| Qwen3.5-9B | 296 | 275.3 ms | 49.7 ms | 27.9 tok/s | 9,849 MB |

这些数值只描述该后端和输入。以 8B 的 32.1 tok/s 估算，生成 64 个 token 约需 2 秒，尚有图像处理、输入预填充和排队开销。Qwen3.5-9B 是可再比较的多模态候选，未纳入本仓库的 Qwen3-VL 权重配置。

本仓库走 llama.cpp CUDA + GGUF，方便在板上直接编译、下载两份成品权重并切换模型。它和上述 NVIDIA 引擎的量化方式、算子、上下文与软件版本均不同。**没有本仓库在你的板上的实测速度**。若以 15 或 25 tok/s 两种假设安排调试时间，64 个输出 token 单解码分别约 4.3 或 2.6 秒。实际结果请看 `bench`。

## 统一内存与 SSD 估算

- 默认两文件为 6,186,814,624 字节，约 5.76 GiB。按[官方 8B 配置](https://huggingface.co/Qwen/Qwen3-VL-8B-Instruct/blob/main/config.json)，36 层、8 个 KV 头、头维度 128，FP16 KV、单并发 8192 上下文约为 `2 × 36 × 8 × 128 × 8192 × 2 = 1.125 GiB`。权重与 KV 合计约 6.89 GiB，仅供估计。
- CUDA 工作区、视觉中间张量、文件映射和系统开销随输入与后端变化。首轮可给整个推理进程预留 12 至 16 GiB 作为规划余量，用 `tegrastats` 检查峰值。30B 和 32B 的 Q4 权重容量也有机会装下，响应和共载稳定性需另测。
- 标称 256 GB SSD 约为 238 GiB，分区和系统会占去一部分。建议先留 30 GiB 空闲给默认模型及编译，试多模型时先检查 `df -h .`。`.part` 校验后同目录改名，无需额外复制一整份。长时间录像与日志需另做空间预算。

## 何时调整

先保持功耗档、输入图、分辨率和提示语一致。用正常、空桌、同款多件、遮挡、手进入、反光和小物体等照片测试，单独记录误接受、漏检、框准确性和 P95 时延。若等待过久，缩短回答或对照 4B。若小物体常丢失，先调相机距离、光线和输入长边，再比较 Q8 或大模型。以现场指标决定配置。

模型只参与秒级语义判断。高频视觉追踪、伺服、碰撞检测和急停应由独立系统承担。运动中的目标尤其不能直接沿用数秒前的单帧位置。

## 版本依据

- [Qwen 官方多模态 GGUF 使用说明](https://huggingface.co/Qwen/Qwen3-VL-8B-Instruct-GGUF) 和 [8B 模型卡](https://huggingface.co/Qwen/Qwen3-VL-8B-Instruct)
- [JetPack 6.2.3](https://developer.nvidia.com/embedded/jetpack-sdk-623)、[JetPack 归档](https://developer.nvidia.com/embedded/jetpack-archive)、[Orin CUDA 计算能力 8.7](https://developer.nvidia.com/cuda/gpus)
- [llama.cpp b8157 编译说明](https://github.com/ggml-org/llama.cpp/blob/b8157/docs/build.md)、[图像输入](https://github.com/ggml-org/llama.cpp/blob/b8157/docs/multimodal.md)、[服务契约](https://github.com/ggml-org/llama.cpp/blob/b8157/tools/server/README.md)
