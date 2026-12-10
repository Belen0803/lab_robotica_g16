
xhost +local:docker
docker run -it \
    --rm \
    --env="DISPLAY=$DISPLAY" \
    --env="QT_X11_NO_MITSHM=1" \
    --env="ROS_DOMAIN_ID=30" \
    --volume="/tmp/.X11-unix:/tmp/.X11-unix" \
    --name lab_rob_container \
    --net=host \
    --privileged \
    --mount type=bind,source=/mnt/c/Users/irene/lab_rob_shared,target=/home/irene/lab_rob_shared \
    lab_rob_image \
    bash
