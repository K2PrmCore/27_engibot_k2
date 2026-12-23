// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from engibot_interfaces:msg/ControlCommand.idl
// generated code does not contain a copyright notice
#define NPY_NO_DEPRECATED_API NPY_1_7_API_VERSION
#include <Python.h>
#include <stdbool.h>
#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-function"
#endif
#include "numpy/ndarrayobject.h"
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif
#include "rosidl_runtime_c/visibility_control.h"
#include "engibot_interfaces/msg/detail/control_command__struct.h"
#include "engibot_interfaces/msg/detail/control_command__functions.h"

#include "rosidl_runtime_c/string.h"
#include "rosidl_runtime_c/string_functions.h"

ROSIDL_GENERATOR_C_IMPORT
bool std_msgs__msg__header__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * std_msgs__msg__header__convert_to_py(void * raw_ros_message);
ROSIDL_GENERATOR_C_IMPORT
bool geometry_msgs__msg__twist__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * geometry_msgs__msg__twist__convert_to_py(void * raw_ros_message);
ROSIDL_GENERATOR_C_IMPORT
bool geometry_msgs__msg__twist__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * geometry_msgs__msg__twist__convert_to_py(void * raw_ros_message);

ROSIDL_GENERATOR_C_EXPORT
bool engibot_interfaces__msg__control_command__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[55];
    {
      char * class_name = NULL;
      char * module_name = NULL;
      {
        PyObject * class_attr = PyObject_GetAttrString(_pymsg, "__class__");
        if (class_attr) {
          PyObject * name_attr = PyObject_GetAttrString(class_attr, "__name__");
          if (name_attr) {
            class_name = (char *)PyUnicode_1BYTE_DATA(name_attr);
            Py_DECREF(name_attr);
          }
          PyObject * module_attr = PyObject_GetAttrString(class_attr, "__module__");
          if (module_attr) {
            module_name = (char *)PyUnicode_1BYTE_DATA(module_attr);
            Py_DECREF(module_attr);
          }
          Py_DECREF(class_attr);
        }
      }
      if (!class_name || !module_name) {
        return false;
      }
      snprintf(full_classname_dest, sizeof(full_classname_dest), "%s.%s", module_name, class_name);
    }
    assert(strncmp("engibot_interfaces.msg._control_command.ControlCommand", full_classname_dest, 54) == 0);
  }
  engibot_interfaces__msg__ControlCommand * ros_message = _ros_message;
  {  // header
    PyObject * field = PyObject_GetAttrString(_pymsg, "header");
    if (!field) {
      return false;
    }
    if (!std_msgs__msg__header__convert_from_py(field, &ros_message->header)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // manager_session
    PyObject * field = PyObject_GetAttrString(_pymsg, "manager_session");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->manager_session = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // sequence
    PyObject * field = PyObject_GetAttrString(_pymsg, "sequence");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->sequence = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // authorization_generation
    PyObject * field = PyObject_GetAttrString(_pymsg, "authorization_generation");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->authorization_generation = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // source
    PyObject * field = PyObject_GetAttrString(_pymsg, "source");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->source, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // swerve_mode
    PyObject * field = PyObject_GetAttrString(_pymsg, "swerve_mode");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->swerve_mode = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // chassis_twist
    PyObject * field = PyObject_GetAttrString(_pymsg, "chassis_twist");
    if (!field) {
      return false;
    }
    if (!geometry_msgs__msg__twist__convert_from_py(field, &ros_message->chassis_twist)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // gimbal_mode
    PyObject * field = PyObject_GetAttrString(_pymsg, "gimbal_mode");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->gimbal_mode = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // gimbal_yaw_rate
    PyObject * field = PyObject_GetAttrString(_pymsg, "gimbal_yaw_rate");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->gimbal_yaw_rate = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // arm_mode
    PyObject * field = PyObject_GetAttrString(_pymsg, "arm_mode");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->arm_mode = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // arm_twist
    PyObject * field = PyObject_GetAttrString(_pymsg, "arm_twist");
    if (!field) {
      return false;
    }
    if (!geometry_msgs__msg__twist__convert_from_py(field, &ros_message->arm_twist)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // gantry_mode
    PyObject * field = PyObject_GetAttrString(_pymsg, "gantry_mode");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->gantry_mode = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // gantry_vx
    PyObject * field = PyObject_GetAttrString(_pymsg, "gantry_vx");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->gantry_vx = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // gantry_vy
    PyObject * field = PyObject_GetAttrString(_pymsg, "gantry_vy");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->gantry_vy = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * engibot_interfaces__msg__control_command__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of ControlCommand */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("engibot_interfaces.msg._control_command");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "ControlCommand");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  engibot_interfaces__msg__ControlCommand * ros_message = (engibot_interfaces__msg__ControlCommand *)raw_ros_message;
  {  // header
    PyObject * field = NULL;
    field = std_msgs__msg__header__convert_to_py(&ros_message->header);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "header", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // manager_session
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->manager_session);
    {
      int rc = PyObject_SetAttrString(_pymessage, "manager_session", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // sequence
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->sequence);
    {
      int rc = PyObject_SetAttrString(_pymessage, "sequence", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // authorization_generation
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->authorization_generation);
    {
      int rc = PyObject_SetAttrString(_pymessage, "authorization_generation", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // source
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->source.data,
      strlen(ros_message->source.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "source", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // swerve_mode
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->swerve_mode);
    {
      int rc = PyObject_SetAttrString(_pymessage, "swerve_mode", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // chassis_twist
    PyObject * field = NULL;
    field = geometry_msgs__msg__twist__convert_to_py(&ros_message->chassis_twist);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "chassis_twist", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // gimbal_mode
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->gimbal_mode);
    {
      int rc = PyObject_SetAttrString(_pymessage, "gimbal_mode", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // gimbal_yaw_rate
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->gimbal_yaw_rate);
    {
      int rc = PyObject_SetAttrString(_pymessage, "gimbal_yaw_rate", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // arm_mode
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->arm_mode);
    {
      int rc = PyObject_SetAttrString(_pymessage, "arm_mode", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // arm_twist
    PyObject * field = NULL;
    field = geometry_msgs__msg__twist__convert_to_py(&ros_message->arm_twist);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "arm_twist", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // gantry_mode
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->gantry_mode);
    {
      int rc = PyObject_SetAttrString(_pymessage, "gantry_mode", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // gantry_vx
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->gantry_vx);
    {
      int rc = PyObject_SetAttrString(_pymessage, "gantry_vx", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // gantry_vy
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->gantry_vy);
    {
      int rc = PyObject_SetAttrString(_pymessage, "gantry_vy", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}
