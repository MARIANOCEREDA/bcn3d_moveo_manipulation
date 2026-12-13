# bcn_perception architecture

The perception pipeline, from the camera depth image to the depth image and cloud of the objects on the table, and the detections of those objects, served on request through the `detect_object` action. Edit the Mermaid source below as the pipeline grows; GitHub and VS Code (with a Mermaid extension) render it.

```mermaid
flowchart LR
    %% ---------- Topics ----------
    in_depth[/"/camera/depth_image<br/>sensor_msgs/Image 32FC1<br/>frame: camera_left_camera_optical_frame"/]
    in_info[/"/camera/camera_info<br/>sensor_msgs/CameraInfo"/]
    out_depth[/"/depth_image/workspace<br/>sensor_msgs/Image, same encoding and frame<br/>objects only, everything else = 0"/]
    out_points[/"/points/workspace<br/>sensor_msgs/PointCloud2<br/>XYZ, unorganised, optical frame"/]
    out_detections[/"/objects/detections<br/>vision_msgs/Detection3DArray<br/>3D box: centre + size"/]

    %% ---------- workspace_detector node ----------
    subgraph workspace_detector["workspace_detector (lifecycle node, WorkspaceDetectorNode)"]
        direction LR
        to_cv["to_cv<br/>Image → cv::Mat (no copy)"]
        init_camera["init_camera<br/>intrinsics, once"]
        found{"workspace<br/>found?"}

        subgraph search["Workspace search (runs until a plane is found)"]
            direction TB
            to_cloud["WorkspaceSegmenter::to_cloud<br/>backproject, organised,<br/>pixels deeper than max_workspace_depth = NaN"]
            subgraph plane_limits_finder["PlaneLimitsFinder::find_plane"]
                direction TB
                voxel["Voxel grid 1 cm<br/>skips non-finite points"]
                ransac["Iterative RANSAC<br/>up to 5 planes, each ≥ 5 % of points"]
                closest["Select the plane closest<br/>to the camera (inlier centroid)"]
                refine["Least-squares refit<br/>on full-cloud inliers, 5 iterations"]
                voxel --> ransac --> closest --> refine
            end
            set_workspace["WorkspaceSegmenter::set_workspace<br/>convex hull of the inliers<br/>in plane coordinates"]
            to_cloud --> voxel
            refine -- "plane + inliers" --> set_workspace
        end

        subgraph segmenter["WorkspaceSegmenter::segment (every image, in place)"]
            keep["Keep a pixel if its height above the plane<br/>is in [min, max] and its foot is inside the hull;<br/>else 0 (holes too)"]
        end

        to_msg["to_msg<br/>kept points → PointCloud2"]

        to_cv --> found
        init_camera --> to_cloud
        init_camera --> keep
        found -- no --> to_cloud
        set_workspace --> keep
        found -- yes --> keep
        keep --> to_msg
    end

    %% ---------- object_detector node ----------
    subgraph object_detector["object_detector (lifecycle node, ObjectDetectorNode)"]
        direction LR
        make_mask["mask = depth > 0"]
        subgraph object_localizer["ObjectLocalizer::locate_objects"]
            direction TB
            clean["5x5 open + close"]
            label["connectedComponentsWithStats"]
            box["Per component: 3D box (2.5σ outlier cut)<br/>+ pixel bbox"]
            clean --> label --> box
        end
        to_detections["to_detections_msg<br/>drop boxes within exclusion_radius (robot base)<br/>Cluster → Detection3D"]
        make_mask --> clean
        box --> to_detections
    end

    %% ---------- detect_object_action_server node ----------
    subgraph detect_object_action_server["detect_object_action_server (plain node, DetectObjectActionServer)"]
        direction LR
        wait_next["Goal: wait up to 5 s<br/>for the next detections"]
    end
    action_detect[/"detect_object<br/>bcn_perception_interfaces/DetectObject<br/>result: Detection3DArray"/]

    in_depth --> to_cv
    in_info --> init_camera
    out_depth --> make_mask
    in_info --> box
    to_detections --> out_detections
    out_detections --> wait_next
    wait_next --> action_detect
    keep --> out_depth
    to_msg --> out_points

    %% ---------- Styles ----------
    classDef topic fill:#e3f2fd,stroke:#1565c0,color:#0d47a1
    classDef lib fill:#f1f8e9,stroke:#558b2f,color:#33691e
    classDef step fill:#fafafa,stroke:#616161,color:#212121
    class in_depth,in_info,out_depth,out_points,out_detections,action_detect topic
    class to_cloud,voxel,ransac,closest,refine,set_workspace,keep,clean,label,box lib
    class to_cv,init_camera,found,to_msg,make_mask,to_detections,wait_next step
```

## Blocks

| Block | Code | Role |
|---|---|---|
| `workspace_detector` | `ros/workspace_detector/` (`WorkspaceDetectorNode`) | Lifecycle node: subscribes to the depth image and camera info, finds the table plane once, then keeps only the objects on it in every depth image. Publishes nothing until the plane is found. |
| `object_detector` | `ros/object_detector/` (`ObjectDetectorNode`) | Lifecycle node: turns the workspace depth image into a mask, localizes the objects, drops those centred within `exclusion_radius` of the robot base's axis (the robot itself, seen by the camera across the table) and publishes the rest as a `Detection3DArray`. |
| `detect_object_action_server` | `ros/object_detector/` (`DetectObjectActionServer`) | Plain node: serves the `detect_object` action and answers each goal with the next `/objects/detections` message (5 s timeout). Used by the `DetectObject` BT plugin in `bcn_behavior`. |
| Object localization | `cpp/object_localizer/` (`ObjectLocalizer`) | Splits the mask into objects and returns each one's 3D box and pixel box (`Cluster`). |
| Plane detector | `cpp/plane_limits_finder/` (`PlaneLimitsFinder`) | Finds the plane closest to the camera, refits it by least squares and returns it with its inliers. |
| Segmentation | `cpp/workspace_segmenter/` (`WorkspaceSegmenter`) | Backprojects the depth image, stores the plane's extent (convex hull) and sets every non-object pixel to 0. |
| Shared types | `cpp/common/` | `AxisLimits`, `AxisLimitsPcl`, `to_axis_limits()`, camera model (`camera_utils.hpp`). |

`cpp/pcl_passthrough_filter/` and `cpp/depth_image_filter/` are still built but no node uses them.
