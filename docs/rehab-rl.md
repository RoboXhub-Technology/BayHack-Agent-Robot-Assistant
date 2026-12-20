# 术后上肢康复的受约束离线强化学习

`bayhack.rehab_rl` 训练的是训练难度和辅助强度策略。它不连接 ROS 或 CAN，也不产生原始电机角度。临床协议提供每位患者的硬安全边界，策略只在通过边界的高层动作中选择。

当前支持三个独立的术式标签

- `rotator_cuff_repair`
- `total_shoulder_arthroplasty`
- `elbow_surgery`

三种术式不能共用一套角度限制。协议文件需要由医生或治疗师填写术式、术后天数、阶段、六个解剖动作轴的安全范围、最大速度、最大辅助比例和最大活动范围比例。示例范围只用于离线演示，不能直接用于患者。

## 训练数据格式

数据集是 JSONL，每行表示一个离线转移。动作是高层策略参数，不是机械臂关节角。

```json
{
  "state": {
    "pain": 1.0,
    "fatigue": 2.0,
    "tracking_error_mm": 4.0,
    "smoothness": 0.8,
    "active_effort": 0.7,
    "compensation": 0.1,
    "rom_margin": 0.6
  },
  "action": {
    "assist_level": 0.25,
    "speed_scale": 0.4,
    "rom_scale": 0.4,
    "repetitions": 3,
    "rest_s": 60
  },
  "reward": 1.2,
  "next_state": {
    "pain": 1.0,
    "fatigue": 2.2,
    "tracking_error_mm": 3.8,
    "smoothness": 0.82,
    "active_effort": 0.7,
    "compensation": 0.1,
    "rom_margin": 0.6
  },
  "done": false,
  "safety_violation": false
}
```

## 离线演示

下面的命令只生成合成数据和策略文件，不连接机械臂。合成协议明确标记为未经过临床批准。

```bash
python3 -m bayhack.rehab_rl demo \
  --surgery rotator_cuff_repair \
  --dataset runs/rehab_rl_demo.jsonl \
  --out runs/rehab_rl_demo_policy.json
```

从真实的、经过脱敏和标注的离线数据训练，需要另外提供协议文件。

仓库中的 [协议示例](../examples/rehab-rl-protocol.example.json) 是合成演示配置，`clinician_approved` 为 `false`。不能直接用于患者。

```bash
python3 -m bayhack.rehab_rl train \
  --dataset runs/postop_rehab.jsonl \
  --protocol runs/rotator_cuff_week6.json \
  --out runs/rotator_cuff_policy.json
```

训练出的策略只选择高层动作。使用策略时仍需要临床协议和状态输入。

```bash
python3 -m bayhack.rehab_rl select \
  --policy runs/rotator_cuff_policy.json \
  --state runs/current_state.json
```

策略使用保守型离散 Q 学习。未在数据集中充分出现的状态动作组合会受到惩罚，当前状态下没有通过协议的动作时直接拒绝。在线训练、自由探索、自动修改临床边界和真机执行都没有接入这个模块。

## 后续接入边界

模块里的 `generate_candidate()` 已经可以在六个解剖动作轴上生成受协议边界限制的短轨迹候选。强化学习策略输出辅助比例、速度比例、活动范围比例、重复次数和休息时间，方向由任务规划器提供。候选仍停留在解剖动作空间，不会直接转换成 B601-RS 关节角。下一阶段需要单独实现临床协议到机器人工作空间的映射，最后交给现有的官方角度限位、速度加速度检查、运动学检查和到位反馈流程。

如果要实现机械臂托举，还需要确认末端支撑结构、力或力矩反馈、机械顺应性、患者脱离方式和治疗师实体停止入口。当前位置控制接口本身不能证明安全的被动托举能力。

公开依据包括 [AAOS 肩袖损伤指南](https://www.aaos.org/globalassets/quality-and-practice-resources/rotator-cuff/rotator-cuff-2025/rotator-cuff-cpg.pdf)、[ASSET 肩关节置换共识](https://pmc.ncbi.nlm.nih.gov/articles/PMC8262512/)、[Oxford 肩袖修复术后指南](https://www.ouh.nhs.uk/media/k3gdunou/rotator-cuff-repair.pdf)、[CAULIN 上肢评估建议](https://pmc.ncbi.nlm.nih.gov/articles/PMC8573909/) 和 [机器人按需辅助研究](https://pmc.ncbi.nlm.nih.gov/articles/PMC9813438/)。这些资料用于建立研究框架，不能替代患者的手术记录和临床处方。
