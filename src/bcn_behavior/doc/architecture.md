# bcn_behavior architecture

The behavior trees loaded by `tree_executor`, with the ROS action each leaf calls. Edit the Mermaid source below as trees change; GitHub and VS Code (with a Mermaid extension) render it.

## test_pick

```mermaid
flowchart TB
    root(["test_pick"]) --> seq["Sequence"]

    seq --> n1["MoveToNamedState<br/>arm → home<br/><i>/move_to_named_state</i>"]
    seq --> n2["MoveToNamedState<br/>gripper → open<br/><i>/move_to_named_state</i>"]
    seq --> retry["RetryUntilSuccessful<br/>3 attempts"]
    retry --> n3["DetectObject<br/><i>/detect_object</i>"]
    seq --> n4["ComputeGraspPoses<br/><i>/compute_grasp_poses</i>"]
    seq --> n5["MoveToPose<br/>arm → pre_grasp_pose<br/><i>/move_to_pose</i>"]
    seq --> n6["MoveToPose<br/>arm → grasp_pose<br/><i>/move_to_pose</i>"]
    seq --> n7["MoveToNamedState<br/>gripper → close<br/><i>/move_to_named_state</i>"]
    seq --> n8["MoveToPose<br/>arm → lift_pose<br/><i>/move_to_pose</i>"]

    classDef control fill:#ede7f6,stroke:#4527a0,color:#311b92
    classDef leaf fill:#fff3e0,stroke:#ef6c00,color:#e65100
    class root,seq,retry control
    class n1,n2,n3,n4,n5,n6,n7,n8 leaf
```

## test_move_to_pose_and_named_state

```mermaid
flowchart TB
    root(["test_move_to_pose_and_named_state"]) --> seq["Sequence"]

    seq --> n1["MoveToNamedState<br/>gripper → open<br/><i>/move_to_named_state</i>"]
    seq --> n2["DetectObject<br/><i>/detect_object</i>"]
    seq --> n3["MoveToPose<br/>arm → fixed pose<br/><i>/move_to_pose</i>"]
    seq --> n4["MoveToNamedState<br/>gripper → close<br/><i>/move_to_named_state</i>"]
    seq --> n5["MoveToNamedState<br/>arm → home<br/><i>/move_to_named_state</i>"]

    classDef control fill:#ede7f6,stroke:#4527a0,color:#311b92
    classDef leaf fill:#fff3e0,stroke:#ef6c00,color:#e65100
    class root,seq control
    class n1,n2,n3,n4,n5 leaf
```

## Leaves and their actions

| BT node | ROS action |
|---|---|
| `MoveToNamedState` | `/move_to_named_state` (`bcn_manipulation_msgs/MoveToNamedState`) |
| `MoveToPose` | `/move_to_pose` (`bcn_manipulation_msgs/MoveToPose`) |
| `ComputeGraspPoses` | `/compute_grasp_poses` (`bcn_manipulation_msgs/ComputeGraspPoses`) |
| `DetectObject` | `/detect_object` (`bcn_perception_interfaces/DetectObject`) |
