#!/usr/bin/python
#-*-coding:utf-8 -*-
import numpy as np
import cv2
import yaml
import os
import argparse
# import rosbags as rosbag
from sensor_msgs.msg import Image, Imu
import rospy
import time
import cv_bridge

# parser = argparse.ArgumentParser(description="Smart SLAM log converter.")
# parser.add_argument('-i', '--input', type=str, default=os.getcwd(), help='in dir')
# parser.add_argument('-m', '--merge_limit_ms', type=int, default=10)
# parser.add_argument('-o', '--output', type=str, default="ros.bag")
# parser.add_argument('-f', '--filter_dynamic', type=bool, default=True)
# args = parser.parse_args()


class CamRecord:
    def __init__(self, time, path):
        self.time = time
        self.path = path


class CameraConfig:
    def __init__(self, img_path):
        file_names = os.listdir(img_path)
        file_names = [item for item in file_names if item.find('png') >= 0]
        file_names = sorted(file_names, key=lambda x: int(x.split('.')[0]))

        self.img_file_list = [CamRecord(int(item.split('.')[0]), os.path.join(img_path, item)) for item in file_names if
                              item.find('png') >= 0 or item.find('jpg') >= 0]
        print('{} has {} images'.format(img_path, len(self.img_file_list)))


class MultiCam:
    def __init__(self, cam_list):
        self.cams = cam_list
        self.img_list = self.merge_list([item.img_file_list for item in cam_list])
        print('merge_result {} image pairs for {} cameras'.format(len(self.img_list), len(self.cams)))

    def merge_list(self, full_time_list):
        if (len(full_time_list) == 1):
            return [[item] for item in full_time_list[0]]
        idx_list = np.zeros((len(full_time_list)), dtype=np.int)
        max_list = np.zeros((len(full_time_list)), dtype=np.int)
        for ii in range(idx_list.shape[0]):
            max_list[ii] = len(full_time_list[ii])
        # 每轮找到一个最小的，剩下的距离最小值小于100ms则可合并，如果满合并，则成功一个元素
        # 如果不满合并，则合并成功的idx增加
        # 如果一个处理完毕，则返回
        done = False
        ret = []
        while not done:
            get_min = -1  # 任何一个idx为空，则返回-1
            min_time = 99999999999
            for ii in range(idx_list.shape[0]):
                time_img_list = full_time_list[ii]
                time_img_obj = time_img_list[idx_list[ii]]
                if min_time > time_img_obj.time:
                    min_time = time_img_obj.time
                    get_min = ii

            last_merge = []
            # try merge
            for ii in range(idx_list.shape[0]):
                time_img_list = full_time_list[ii]
                if ii == get_min:
                    last_merge.append(time_img_list[idx_list[ii]])
                    idx_list[get_min] += 1
                    continue
                while time_img_list[idx_list[ii]].time < min_time:
                    idx_list[ii] += 1
                if time_img_list[idx_list[ii]].time - 10 < min_time:
                    # success merge
                    last_merge.append(time_img_list[idx_list[ii]])
                    idx_list[ii] += 1

            if (len(last_merge) == idx_list.shape[0]):
                ret.append(last_merge)

            for ii in range(idx_list.shape[0]):
                if idx_list[ii] >= max_list[ii]:
                    done = True
                    break


        return ret

    def __getitem__(self, index):
        return self.cams, self.img_list[index]

    def __len__(self):
        return len(self.img_list)


def do_job(path, start_time):
    camera_path = os.path.join(path, 'camera')
    cam_list = []

    ldr_path = os.path.join(path, 'RRLDR_fprintf.log')

    path_list = os.listdir(camera_path)

    if (len(path_list) == 1):
        cam_list.append(CameraConfig(os.path.join(camera_path, path_list[0])))
    else:
        for ii in range(len(path_list)):
            cam_list.append(CameraConfig(os.path.join(camera_path, path_list[ii])))

    multi_cam = MultiCam(cam_list)
    print(len(multi_cam.img_list))

    topic_list = ['/cam0/image_raw', '/cam1/image_raw']
    pub = [rospy.Publisher(topic, Image, queue_size=10) for topic in topic_list]
    pub.append(rospy.Publisher('/imu0', Imu, queue_size=1000))

    with open(ldr_path, 'r') as f:
        ldr_data = f.readlines()
        ldr_data = [item for item in ldr_data if item.find('imu') > 0]
        imu_data = []
        for line_ldr in ldr_data:
            item = line_ldr.split(' ')
            imu_data.append([float(item[0]),
                             float(item[2]), float(item[3]), float(item[4]),
                             float(item[5]), float(item[6]), float(item[7]),
                             float(item[8]), float(item[9]), float(item[10]), float(item[11])
                             ])
    # print imu_data
    bridge = cv_bridge.CvBridge()
    prev_time = -1
    for kk, mcam in enumerate(multi_cam):
        cams, images = mcam
        curr_time_ms = images[ii].time

        while len(imu_data) > 0:
            curr_imu = imu_data[0]
            curr_imu_ms = int(curr_imu[0])
            print curr_imu_ms, curr_time_ms
            if(curr_imu_ms <= curr_time_ms):
                print curr_imu_ms
                ros_imu = Imu()
                ros_imu.header.stamp.secs = int(curr_imu_ms / 1000)
                ros_imu.header.stamp.nsecs = int(curr_imu_ms % 1000) * 1000 * 1000
                ros_imu.linear_acceleration.x = curr_imu[1]
                ros_imu.linear_acceleration.y = curr_imu[2]
                ros_imu.linear_acceleration.z = curr_imu[3]
                ros_imu.angular_velocity.x = curr_imu[4]
                ros_imu.angular_velocity.y = curr_imu[5]
                ros_imu.angular_velocity.z = curr_imu[6]
                ros_imu.orientation.x = curr_imu[7]
                ros_imu.orientation.y = curr_imu[8]
                ros_imu.orientation.z = curr_imu[9]
                ros_imu.orientation.w = curr_imu[10]
                ros_imu.header.frame_id = 'map'
                pub[2].publish(ros_imu)
                imu_data.pop(0)
            else:
                break


        for ii in range(len(cams)):
            cv_image = cv2.imread(images[ii].path)
            ros_image = Image()
            ros_image = bridge.cv2_to_imgmsg(cv_image, encoding="bgr8")
            ros_image.header.stamp.secs = int(images[ii].time / 1000)
            ros_image.header.stamp.nsecs = int(images[ii].time % 1000) * 1000 * 1000
            # ros_image.encoding='bgr8'
            # ros_image.height = cv_image.shape[0]
            # ros_image.width = cv_image.shape[1]
            # ros_image.step = cv_image.shape[1]
            # ros_image.data = cv_image.tobytes()
            # print cv_image.shape
            pub[ii].publish(ros_image)
        prev_time = curr_time_ms
        time.sleep(0.02)


if __name__ == '__main__':

    rospy.init_node('talker', anonymous=True)
    do_job('/home/libaoyu/mnt/nvme0n1/dataset/butchart/stereo_rectify/MK2-12_normal_z_0.4m_rectified_data', 0)
