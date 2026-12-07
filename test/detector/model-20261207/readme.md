# 2026-12-07 模型离线回归与训练记录

本目录只含新模型新增资料，现有检测器与M5单元测试不复制。运行部署见[模型更新说明](../../../design_module/M4/模块说明文档/模型更新-20261207.md)。新实时证据另见[test/flow/M0-M4](../../flow/M0-M4/model-20261207/readme.md)，不把离线回归写成实时测试。

## 30张远小目标复核

从[本轮Release](https://github.com/YYSY-FISH7/ai4/releases/tag/m4-drone-finetuned-20261207)下载新ONNX、`m4-data-20261207.tar.gz`与`SHA256SUMS`，在独立目录校验并解压。该附件的原图/标签字节不变，仅将索引改为包内相对路径，内含train930/val327/test379和逐文件SHA。

在已有ai4工程的Python3.8隔离环境执行：

```bash
source /opt/ros/noetic/setup.bash
export PYTHONPATH="$PWD/lib/m4:$PWD/lib/m4_onnx${PYTHONPATH:+:$PYTHONPATH}"
python3 -B test/detector/model-20261207/python/evaluate_far.py \
  --model "$PWD/lib/m4_onnx/model/yolo11s-drone-finetuned-20261207.onnx" \
  --data /解压实际目录/m4-data-20261207/far-test \
  --output /新的输出位置/far-results.json
```

输出文件已存在时拒绝覆盖。输入使用未裁切、未旋转的原图，固定640/.50/IoU.45/max20/ORT1-1。应复核18/30正确检出（class0、IoU≥.50）；这些框远小于2%，不要求置信度>0.80。剩余12张失败均保留。`result/all30.csv`和`image/far-change-overview.png`展示全部30结果及全部变化，拼图只为观察，不作为推理输入。

## 已完成的实际结果

| 同输入离线回归 | 上一旋转模型 | 新模型 |
|---|---:|---:|
| 极远小目标 | 13/30 | 18/30 |
| 另一组远小目标 | 15/24 | 15/24 |
| 大目标旋转图 | 128/128 | 128/128 |
| 近距清晰/新清晰/遮挡图 | 108/108、24/24、24/24 | 相同 |
| 连续遮挡原帧 | 41/41 | 41/41 |
| 两批旋转原帧 | 502/502、479/479 | 相同 |
| 无目标图片误检 | 0/41 | 0/41 |

近距联合判据为正确drone框IoU≥.50、预测框>2%、原始置信度>0.80。已有测试已被观察，不是新盲测；原测试集从未加入训练。详`log/offline-comparison.json`、三个历史原帧回归JSON以及真实选择日志。历史回放遮挡使用可见轮廓参考，不称完整遮挡框真值。

## 训练源码与可追溯性

`python/training-snapshot/`是本轮实际运行的原始快照；`plan.json`、`environment.json`、`selection.json`、`training-complete.json`与四轮验证日志保留实际参数和选模过程。只有记录中的本机检查点位置改成Release相对定位，未改数值。训练源码不是检测运行依赖，不在ROS中执行。

快照需要原父/教师PT、val-rows和原文件锁清单，不能脱离这些文件直接重跑；本次Release提供已选学生PT、原始数据划分和相对路径索引，正常部署不需要复训。父/教师哈希与实际导出版本在模型更新说明中，不编造基础权重未知项。本次没有重新训练、导出或重跑旧大型实验。

固定930训练图、327验证图、379测试图，2034条加权训练路径；实际4轮，验证选择第1轮。预检一度缺少box默认配置，修正后再训练；正式指导项、梯度检查记录在`teacher-telemetry.jsonl`与`loss-preflight.json`。没有消融实验，不单独断言收益原因。原9970项模型/数据锁定文件的哈希检查不变。

原M5不变，ID重建限制不在本轮模型训练中被解决。原有单元测试的旧历史通过数字不冒充本轮新运行结果；本次提交所需的轻量回归日志独立记录。

## 本次发布检查结果

`regression.log/xml`记录104项通过、零失败/跳过和5条原有警告。`release-verification.json`记录9项公开附件真实回下载及大小/SHA核对；`public-archive-member-verification.json`记录3277项数据和249项证据的内部SHA核验。

`ubuntu-public-download-check.json`与`ubuntu-public-download.log`是原VM在线连接拒绝的失败记录，不写成下载通过。`ubuntu-manual-transfer-preflight.json`与`ubuntu-manual-transfer-preflight.log`记录把公开回下载原件传入隔离目录后的实际SHA检查、重复跳过和ONNX入口预检通过；不代表新仿真实验或队友VM部署已成功。网络受限时的手动放置方法见模型更新说明。
