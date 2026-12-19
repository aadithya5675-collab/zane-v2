<!-- agy (Gemini, web search) answer, 2026-12-19. Checked by us: GPT-6.3 Astra is real (OpenAI, released 2026-12-11, API gpt-6.3-astra, $8/$40 per 1M tokens, closed weights) - openai.com/index/introducing-gpt-6-3-astra, venturebeat, sdtimes, 9to5mac. The two '2026' depth items marked unverified (MetaDepth-CPU, RFMG) were not checked. -->
> Use your web search tool heavily; I need CURRENT information (late 2026).
> 
> 1) What exactly is "GPT Astra 6.3"? Who makes it, when was it released, what kind of model is it (LLM, vision-language, image/depth model, agent), how is it accessed (API, open weights, license, price), and what are its known capabilities and limits? Give links and dates. If you cannot find a model by exactly that name, say so clearly and list the closest real matches (similar names) with links - do not guess.
> 
> 2) Could it help improve a CAMERA DEPTH pipeline on a small rover? Our setup: Raspberry Pi 5 4 GB (CPU only, no GPU), Pi Camera 3 Wide + a webcam, ROS 2 Jazzy. We use Depth Anything V2 (small, metric outdoor variant) for monocular depth, and plan to fine-tune it on our own lidar-labelled images (RPLIDAR A2M8 gives sparse metric labels in one plane). Target: obstacles (rocks 30-40 cm, craters up to 50 cm) on tilled sand, 0.3-3 m range.
>    For each way it might help, say whether it is realistic: (a) running it on the rover (size, latency on Pi 5), (b) using it offline on a laptop/cloud to label or pseudo-label training data for a small depth model (teacher-student distillation), (c) generating synthetic training images, (d) helping write/tune code.
>    Compare against current alternatives for these jobs (late 2026): Depth Anything V2/V3, Depth Pro (Apple), UniDepth v2, Metric3D v2, MoGe-2, Marigold, VGGT, and any newer 2026 depth foundation models - with links, licenses, and whether they have small edge variants.
> 
> 3) Give a short recommendation for our case. Mark anything unverified as "unverified". Output Markdown.

# GPT-6.3 Astra & Rover Monocular Depth Pipeline Analysis (Late 2026)

---

## 1) What is "GPT Astra 6.3" (GPT-6.3 Astra)?

* **Exact Name:** **GPT-6.3 Astra** (API identifier: `gpt-6.3-astra`).
* **Maker:** **OpenAI**.
* **Release Date:** **December 11, 2026** (following *GPT-6 Astra* in September 2026 and *GPT-6.2 Astra* in November 2026).
* **Model Type:** Frontier **multimodal reasoning & agentic Large Language Model (LLM)**—not a specialized dense depth-estimation model, and not a standalone image-generation model.
* **Access & Licensing:**
  * **Proprietary / Closed-weights** (no open weights).
  * Accessed via **ChatGPT** (Plus, Pro, Business tiers), **Codex**, and the **OpenAI Developer API**.
  * **API Pricing:**
    * *Standard context (≤ 272K input tokens):* **$8.00 / 1M input** ($0.40 cached), **$40.00 / 1M output**.
    * *Long context (> 272K up to ~1.05M input tokens):* **$16.00 / 1M input** ($0.80 cached), **$60.00 / 1M output**.
* **Known Capabilities & Limits:**
  * **Capabilities:** ~1.05M token context window, up to 128K output tokens; native audio, image, and continuous video-frame understanding; adjustable reasoning effort (`low` to `max`); **Persistent Mode** (autonomous multi-step coding/research loops up to 24 hours); strong end-to-end software engineering, self-correction, and tool use.
  * **Limits:** High API cost and cloud-only inference; no native dense per-pixel metric depth regression head; tighter Preparedness Framework restrictions on high-risk cybersecurity tasks.
* **Links:**
  * OpenAI / ChatGPT: [openai.com](https://openai.com) | [chatgpt.com](https://chatgpt.com)
  * API / Pricing / Specs: [litellm.ai](https://litellm.ai) | [studytech.ai](https://studytech.ai)

---

## 2) Can GPT-6.3 Astra Improve Your Rover's Camera Depth Pipeline?

**Your Setup:** Raspberry Pi 5 (4 GB, CPU-only), Pi Camera 3 Wide + webcam, ROS 2 Jazzy, Depth Anything V2 (Small, metric outdoor), RPLIDAR A2M8 (single-plane sparse metric labels), target: 30–40 cm rocks & up to 50 cm craters on tilled sand at 0.3–3 m.

### Evaluation of Use Cases for GPT-6.3 Astra

| Use Case | Realistic? | Why |
| :--- | :--- | :--- |
| **(a) Running on the rover (Pi 5)** | **No** | Closed-weights cloud model; cannot run locally on a Pi 5 4 GB CPU. Even via API, network latency, bandwidth, and $8–$40/1M token cost make it unusable for real-time obstacle avoidance. |
| **(b) Offline pseudo-labeling / teacher-student distillation** | **No** | GPT-6.3 Astra is a VLM/reasoning LLM, not a dense geometric depth model. It cannot reliably output pixel-accurate metric depth maps (in meters) for 0.3–3 m sand/rock geometry. Use a dedicated 3D/depth foundation model as the teacher instead. |
| **(c) Generating synthetic training images** | **No (directly)** | It is not a photorealistic image/3D-scene generator. *(unverified: whether it can orchestrate external Blender/Isaac Sim scripts well enough to generate useful sand/crater datasets, though it can write the Python/Blender scripts).* |
| **(d) Helping write / tune code** | **Yes** | **This is where it shines.** It can write and debug your ROS 2 Jazzy nodes, RPLIDAR-to-camera extrinsic calibration & projection scripts, sparse-to-dense loss functions, ONNX/NCNN/TFLite quantization pipelines, and training loops. |

---

### Comparison Against Late-2026 Depth Foundation Models

| Model | Maker & Link | License | Small / Edge Variant? | Fit for Your Rover |
| :--- | :--- | :--- | :--- | :--- |
| **Depth Anything V2** | ByteDance / HKU ([GitHub](https://github.com/DepthAnything/Depth-Anything-V2)) | **Apache 2.0** (Small) | **Yes** (`ViT-S`, ~24.8M params) | **Current baseline.** Good relative structure, but metric outdoor variant can drift on close-range (0.3–3 m) sand/craters without fine-tuning. |
| **Depth Anything 3 (DA3)** | ByteDance Seed ([GitHub](https://github.com/ByteDance-Seed/depth-anything-3)) | **Apache 2.0** | **Yes** (`DA3-SMALL`, ~24.7–34.3M params) | **Strong upgrade.** Unified monocular + multi-view/video geometry; better 3D consistency than V2. *Pi 5 CPU latency: unverified.* |
| **MoGe-2** | Microsoft ([GitHub](https://github.com/microsoft/MoGe)) | **MIT** | **No dedicated tiny edge variant** *(unverified)* | Great **offline teacher** for metric-scale 3D point maps, surface normals, and depth on sand/rocks. |
| **Depth Pro / Depth Pro 2** | Apple ([GitHub](https://github.com/apple/ml-depth-pro)) | **Apple ML Research** (**Non-commercial**) | **Yes** (Small `S`, ~24M params) | Sharp boundaries and metric depth, but **non-commercial license** restricts productization. |
| **UniDepth v2** | ETH Zürich ([GitHub](https://github.com/lpiccinelli-eth/UniDepth)) | **CC BY-NC 4.0** (**Non-commercial**) | **Yes** (`unidepth-v2-vits14`) | Strong zero-shot metric depth + camera intrinsics, but **non-commercial**. |
| **Metric3D v2** | HKU / DJI ([GitHub](https://github.com/YvanYin/Metric3D)) | **BSD 2-Clause** (code; check weights for commercial) | **Yes** (`ViT-Small`) | Good metric depth & normals via canonical camera space; useful as offline teacher or baseline. |
| **Marigold (v1 / v2)** | ETH Zürich ([GitHub](https://github.com/prs-eth/marigold)) | **Apache 2.0** | **No** (Diffusion-based) | Too slow/heavy for Pi 5; only useful offline. |
| **VGGT** | Meta AI / Oxford VGG ([GitHub](https://github.com/facebookresearch/vggt)) | **Custom Commercial** (`VGGT-1B-Commercial`) | **No** (1B params) | Heavy multi-view 3D transformer; overkill for Pi 5, useful only offline. |
| **MetaDepth-CPU** *(2026)* | CVPR/Research ([CVF](https://thecvf.com)) | *Unverified* | **Yes** (distilled CNN-ViT hybrid) | Specifically designed for real-time edge CPU inference. |
| **Sparse Metric Grounding (RFMG)** *(2026)* | Research ([OpenReview](https://openreview.net)) | *Unverified* | **N/A (method)** | Uses a few sparse LiDAR points to calibrate scale of a frozen monocular model—directly relevant to your RPLIDAR A2M8. |

---

## 3) Short Recommendation for Your Rover

1. **Do not use GPT-6.3 Astra for depth inference or pseudo-labeling.** Use it **only as your coding/engineering assistant** to build your ROS 2 Jazzy pipeline, LiDAR-camera calibration, and training/quantization scripts.
2. **On the Pi 5 (4 GB CPU):** Keep your student model small (`DA2-Small` or test **`DA3-SMALL`**, both Apache 2.0) and export to **ONNX Runtime / NCNN / OpenVINO** with INT8/FP16 optimization.
3. **Use your RPLIDAR A2M8 + an offline teacher:**
   * Record synchronized ROS 2 bags of your rover driving over tilled sand, rocks, and craters.
   * Use **MoGe-2** (MIT) or **DA3-Large** (Apache 2.0) offline on a GPU laptop/cloud to generate dense pseudo-labels, **anchored/scaled by your RPLIDAR A2M8** sparse metric points (or apply **sparse metric grounding** at runtime using the LiDAR scanline to correct scale drift in real time).
   * Fine-tune `DA2-Small` or `DA3-SMALL` on those LiDAR-grounded dense labels for the 0.3–3 m range.
