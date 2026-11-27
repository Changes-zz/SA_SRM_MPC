# 五点配置恢复门槛失败对照

五点配置的 12 轮无噪声及 1 轮轻扰动已完成并保留。复核固定视角 speed_limit_events 发现，重现前已恢复的上限后来被 tentative 再次降低，最晚 1.248 s 才恢复。旧 assessment.json 属于审计修正前，仅用于追溯，不能用于封板；修正后的结论见本轮根目录 selection.json、assessment.json、CRITERIA.md。

两帧确认代码保持不变，最终选四点配置；根目录 final 和 impaired 为重新独立运行的完整 12+4，不与本目录混合。
