#ifndef HHCM_BT_CPP_LIBS_PORT_GEOMETRY_MSGS_CONVERSIONS
#define HHCM_BT_CPP_LIBS_PORT_GEOMETRY_MSGS_CONVERSIONS

#include <behaviortree_cpp/basic_types.h> //for stringview
#include <geometry_msgs/msg/Vector3.hpp>
#include <geometry_msgs/msg/Point.hpp>
#include <geometry_msgs/msg/Quaternion.hpp>
#include <geometry_msgs/msg/TransformStamped.hpp>
#include <geometry_msgs/msg/Pose.hpp>

#include <tf2/transform_datatypes.hpp>
#include <tf2/LinearMath/Transform.hpp>

// Template specialization to converts a string to geometry_msgs::transformStamped.
namespace BT
{
    template <> inline geometry_msgs::msg::Vector3 convertFromString(StringView str)
    {
        if (str.size() == 0) {
            throw RuntimeError("empty stringview");
        }
        
        auto parts = splitString(str, ',');
        if (parts.size() != 3)
        {
            std::string err_str = 
                "invalid input: expected this format: 'x, y, z', received '" + std::string(str) + "'";
            throw RuntimeError(err_str);
        }
        else{
            geometry_msgs::msg::Vector3 output;
            output.x = convertFromString<double>(parts[0]);
            output.y = convertFromString<double>(parts[1]);
            output.z = convertFromString<double>(parts[2]);
            
            return output;
        }
    }    
    
    template <> inline geometry_msgs::msg::Point convertFromString(StringView str)
    {
        if (str.size() == 0) {
            throw RuntimeError("empty stringview");
        }
        
        auto parts = splitString(str, ',');
        if (parts.size() != 3)
        {
            std::string err_str = 
                "invalid input: expected this format: 'x, y, z', received '" + std::string(str) + "'";
            throw RuntimeError(err_str);
        }
        else{
            geometry_msgs::msg::Point output;
            output.x = convertFromString<double>(parts[0]);
            output.y = convertFromString<double>(parts[1]);
            output.z = convertFromString<double>(parts[2]);
            
            return output;
        }
    }

    template <> inline geometry_msgs::msg::Quaternion convertFromString(StringView str)
    {
        if (str.size() == 0) {
            throw RuntimeError("empty stringview");
        }
        
        auto parts = splitString(str, ',');
        if (parts.size() != 4)
        {
            std::string err_str = 
                "invalid input: expected this format: 'x, y, z, w', received '" + std::string(str) + "'";
            throw RuntimeError(err_str);
        }
        else{
            geometry_msgs::msg::Quaternion output;
            output.x = convertFromString<double>(parts[0]);
            output.y = convertFromString<double>(parts[1]);
            output.z = convertFromString<double>(parts[2]);
            output.w = convertFromString<double>(parts[3]);
            
            return output;
        }
    }


    template <> inline geometry_msgs::msg::TransformStamped convertFromString(StringView str)
    {
        if (str.size() == 0) {
            throw RuntimeError("empty stringview");
        }
        
        // Template: ref_frame, child_frame, x, y, z, x_rot, y_rot, z_rot, w_rot
        auto parts = splitString(str, ',');
        if (parts.size() != 9)
        {
            std::string err_str = 
                "invalid input: expected this format: 'ref_frame, child_frame, x, y, z, x_rot, y_rot, z_rot, w_rot', received '" + std::string(str) + "'";
            throw RuntimeError(err_str);
        }
        else{
            geometry_msgs::msg::TransformStamped output;
            output.header.seq = 0; //nobody use this anymore
            output.header.stamp.sec = 0;
            output.header.stamp.nsec = 0;
            output.header.frame_id = parts[0];
            output.child_frame_id = parts[1];
            
            output.transform.translation.x = convertFromString<double>(parts[2]);
            output.transform.translation.y = convertFromString<double>(parts[3]);
            output.transform.translation.z = convertFromString<double>(parts[4]);
            output.transform.rotation.x = convertFromString<double>(parts[5]);
            output.transform.rotation.y = convertFromString<double>(parts[6]);
            output.transform.rotation.z = convertFromString<double>(parts[7]);
            output.transform.rotation.w = convertFromString<double>(parts[8]);
            
            return output;
        }
    }

    template <> inline geometry_msgs::msg::Pose convertFromString(StringView str)
    {
        if (str.size() == 0) {
            throw RuntimeError("empty stringview");
        }
        
        auto parts = splitString(str, ',');
        if (parts.size() != 7)
        {
            std::string err_str = 
                "invalid input: expected this format: 'x, y, z, rot_x, rot_y, rot_z, rot_w', received '" + std::string(str) + "'";
            throw RuntimeError(err_str);
        }
        else{
            geometry_msgs::msg::Pose output;
            output.position.x = convertFromString<double>(parts[0]);
            output.position.y = convertFromString<double>(parts[1]);
            output.position.z = convertFromString<double>(parts[2]);
            output.orientation.x = convertFromString<double>(parts[3]);
            output.orientation.y = convertFromString<double>(parts[4]);
            output.orientation.z = convertFromString<double>(parts[5]);
            output.orientation.w = convertFromString<double>(parts[6]);
            
            return output;
        }
    } 

    template <>
    std::vector<geometry_msgs::msg::Pose> convertFromString<std::vector<geometry_msgs::msg::Pose>>(StringView str)
    {
        auto parts = splitString(str, ';');
        std::vector<geometry_msgs::msg::Pose> output;
        output.reserve(parts.size());
        for(const StringView& part : parts)
        {
            output.push_back(convertFromString<geometry_msgs::msg::Pose>(part));
        }
        return output;
    } 
        
} // end namespace BT

#endif // HHCM_BT_CPP_LIBS_PORT_GEOMETRY_MSGS_CONVERSIONS
