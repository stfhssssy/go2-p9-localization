"""Keep temporary no-data markers out of FAR's persistent obstacle grid.

Only the pinned terrain_analysis/terrain_analysis_ext output is accepted. Both
emit measured height in [0, vehicleHeight), and local no-data markers exactly at
vehicleHeight. Local planners keep the original terrain streams and their unknown
area protection. This node does not fill unknown cells with free-space points.
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
import json


def measured_cloud(message, marker_height):
    """Return cloud, marker count, invalid count; preserve retained point bytes."""
    if not math.isfinite(marker_height) or marker_height<=0:
        raise ValueError('marker_height must be finite and positive')
    if message.header.frame_id!='camera_init':
        raise ValueError('Expected camera_init terrain')
    fields={f.name:f for f in message.fields}
    names=('x','y','z','intensity')
    for name in names:
        f=fields.get(name)
        if f is None or f.datatype!=PointField.FLOAT32 or f.count!=1 or not 0<=f.offset<=message.point_step-4:
            raise ValueError('Expected scalar FLOAT32 terrain field '+name)
    if (message.point_step<=0 or message.row_step<message.width*message.point_step
            or len(message.data)!=message.row_step*message.height):
        raise ValueError('Invalid terrain cloud layout')
    dtype=np.dtype({'names':names,'formats':[('>' if message.is_bigendian else '<')+'f4']*4,
                    'offsets':[fields[n].offset for n in names],'itemsize':message.point_step})
    points=np.ndarray((message.height,message.width),dtype=dtype,buffer=message.data,
                      strides=(message.row_step,message.point_step))
    finite=np.ones(points.shape,dtype=bool)
    for name in names:finite &= np.isfinite(points[name])
    markers=points['intensity']==np.float32(marker_height)
    keep=finite & ~markers
    marker_count=int(np.count_nonzero(markers))
    invalid_count=int(np.count_nonzero(~finite))
    if np.all(keep):return message,marker_count,invalid_count
    # A void view copies the complete original point, including extra fields and
    # padding. Structured-array copies may leave padding bytes uninitialized.
    raw=np.ndarray(points.shape,dtype=f'V{message.point_step}',buffer=message.data,
                   strides=(message.row_step,message.point_step))
    count=int(np.count_nonzero(keep))
    out=PointCloud2(header=message.header,height=1,width=count,fields=message.fields,
                    is_bigendian=message.is_bigendian,point_step=message.point_step,
                    row_step=count*message.point_step,data=raw[keep].tobytes(),is_dense=message.is_dense)
    return out,marker_count,invalid_count


class TerrainFilter(Node):
    def __init__(self):
        super().__init__('p9_far_measured_terrain')
        self.declare_parameter('marker_height',1.5)
        self.marker_height=float(self.get_parameter('marker_height').value)
        if not math.isfinite(self.marker_height) or self.marker_height<=0:
            raise ValueError('Invalid marker_height')
        self.pub=self.create_publisher(PointCloud2,'/p9/navigation/measured_terrain',1)
        self.status_pub=self.create_publisher(String,'/p9/navigation/terrain_filter_status',1)
        self.last={};self.total=0
        self.create_subscription(PointCloud2,'/terrain_map_ext',self.cloud,qos_profile_sensor_data)
        self.create_timer(1.,self.status)
        self.get_logger().info('FAR receives measured terrain only; local no-data obstacle checks remain enabled')

    def cloud(self,message):
        out,removed,invalid=measured_cloud(message,self.marker_height)
        self.total+=removed
        self.last=dict(input_points=message.width*message.height,output_points=out.width*out.height,
                       removed_no_data=removed,removed_invalid=invalid,total_removed_no_data=self.total,
                       source_stamp_ns=message.header.stamp.sec*1000000000+message.header.stamp.nanosec)
        self.pub.publish(out)

    def status(self):
        self.status_pub.publish(String(data=json.dumps(self.last)))


def main():
    rclpy.init();node=None
    try:
        node=TerrainFilter();rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        if node:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
