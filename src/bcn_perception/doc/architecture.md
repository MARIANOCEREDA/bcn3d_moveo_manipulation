# bcn_perception architecture

The perception pipeline, from the camera point cloud and depth image to the workspace cloud and depth image. Edit the Mermaid source below as the pipeline grows; GitHub and VS Code (with a Mermaid extension) render it.

```mermaid
flowchart LR
    %% ---------- Topics ----------
    in_points[/"/camera/points<br/>sensor_msgs/PointCloud2<br/>frame: camera_left_camera_frame"/]
    out_points[/"/points/workspace<br/>sensor_msgs/PointCloud2<br/>XYZ, unorganised"/]
    in_depth[/"/camera/depth_image<br/>sensor_msgs/Image 32FC1<br/>frame: camera_left_camera_optical_frame"/]
    in_info[/"/camera/camera_info<br/>sensor_msgs/CameraInfo"/]
    tf[/"TF<br/>optical frame → cloud frame"/]
    out_depth[/"/depth_image/workspace<br/>sensor_msgs/Image, same encoding and frame<br/>outside pixels = NaN / 0"/]

    %% ---------- workspace_detector node ----------
    subgraph workspace_detector["workspace_detector (lifecycle node, WorkspaceDetectorNode)"]
        direction LR
        to_pcl["to_pcl<br/>PointCloud2 → pcl::PointCloud#lt;PointXYZ#gt;"]
        found{"workspace<br/>found?"}

        subgraph plane_limits_finder["PlaneLimitsFinder (plane detector, runs until a plane is found)"]
            direction TB
            voxel["Voxel grid 1 cm<br/>skips non-finite points"]
            ransac["Iterative RANSAC<br/>up to 5 planes, each ≥ 5 % of points"]
            closest["Select the plane closest<br/>to the camera (inlier centroid)"]
            limits["x/y/z limits of the plane's<br/>inliers in the full cloud"]
            voxel --> ransac --> closest --> limits
        end

        set_limits["set_limits<br/>z max = +inf (keeps objects on the plane)"]

        subgraph passthrough["PCLPassthroughFilter (filtering)"]
            crop["CropBox<br/>keep points inside the x/y/z limits"]
        end

        to_msg["to_msg<br/>pcl::PointCloud → PointCloud2"]

        to_cv["to_cv<br/>Image → cv::Mat (no copy)"]
        init_camera["init_depth_camera<br/>intrinsics + extrinsics, once"]

        subgraph depth_filter["DepthImageFilter (depth filtering, after the workspace is found)"]
            rays["Per-pixel rays<br/>in the cloud frame"]
            blank["Blank pixels whose point<br/>is outside the x/y/z limits"]
            rays --> blank
        end

        to_pcl --> found
        found -- no --> voxel
        limits --> set_limits
        set_limits -- new limits --> crop
        found -- yes --> crop
        crop --> to_msg
        set_limits -- new limits --> blank
        init_camera --> rays
        to_cv --> blank
    end

    in_points --> to_pcl
    to_msg --> out_points
    in_depth --> to_cv
    in_info --> init_camera
    tf --> init_camera
    blank --> out_depth

    %% ---------- Styles ----------
    classDef topic fill:#e3f2fd,stroke:#1565c0,color:#0d47a1
    classDef lib fill:#f1f8e9,stroke:#558b2f,color:#33691e
    classDef step fill:#fafafa,stroke:#616161,color:#212121
    class in_points,out_points,in_depth,in_info,tf,out_depth topic
    class voxel,ransac,closest,limits,crop,rays,blank lib
    class to_pcl,found,set_limits,to_msg,to_cv,init_camera step
```

## Blocks

| Block | Code | Role |
|---|---|---|
| `workspace_detector` | `ros/workspace_detector/` (`WorkspaceDetectorNode`) | Lifecycle node: subscribes to the camera cloud and depth image, finds the workspace once, then filters every cloud and depth image. |
| Plane detector | `cpp/plane_limits_finder/` (`PlaneLimitsFinder`) | Finds the plane closest to the camera and returns the x/y/z limits of its inliers. |
| Filtering | `cpp/pcl_passthrough_filter/` (`PCLPassthroughFilter`) | Crops each cloud to the workspace limits. |
| Depth filtering | `cpp/depth_image_filter/` (`DepthImageFilter`) | Blanks the depth pixels outside the workspace limits, in place. |
| Shared types | `cpp/common/` | `AxisLimits`, `AxisLimitsPcl`, `to_axis_limits()`. |
