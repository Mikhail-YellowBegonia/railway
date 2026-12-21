"""A0.4 train-control ownership contract."""
from model.train_control import TrainControlAuthority, authority_label


assert TrainControlAuthority.PLAN.value == "plan"
assert set(TrainControlAuthority) == {
    TrainControlAuthority.NONE,
    TrainControlAuthority.PLAN,
    TrainControlAuthority.PLAN_PAUSED,
}
assert authority_label(TrainControlAuthority.NONE) == "无运行指令"
assert authority_label(TrainControlAuthority.PLAN) == "调度计划"
assert authority_label(TrainControlAuthority.PLAN_PAUSED) == "计划已暂停"
print("✅ 列车控制权：计划/暂停/无指令三态定义通过")
