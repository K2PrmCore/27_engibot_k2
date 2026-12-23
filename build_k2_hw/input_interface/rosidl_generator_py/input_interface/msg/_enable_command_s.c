// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from input_interface:msg/EnableCommand.idl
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
#include "input_interface/msg/detail/enable_command__struct.h"
#include "input_interface/msg/detail/enable_command__functions.h"


ROSIDL_GENERATOR_C_EXPORT
bool input_interface__msg__enable_command__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[50];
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
    assert(strncmp("input_interface.msg._enable_command.EnableCommand", full_classname_dest, 49) == 0);
  }
  input_interface__msg__EnableCommand * ros_message = _ros_message;
  {  // session
    PyObject * field = PyObject_GetAttrString(_pymsg, "session");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->session = PyLong_AsUnsignedLongLong(field);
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
  {  // swerve_epoch
    PyObject * field = PyObject_GetAttrString(_pymsg, "swerve_epoch");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->swerve_epoch = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // gimbal_epoch
    PyObject * field = PyObject_GetAttrString(_pymsg, "gimbal_epoch");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->gimbal_epoch = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // arm_epoch
    PyObject * field = PyObject_GetAttrString(_pymsg, "arm_epoch");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->arm_epoch = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // gantry_epoch
    PyObject * field = PyObject_GetAttrString(_pymsg, "gantry_epoch");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->gantry_epoch = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * input_interface__msg__enable_command__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of EnableCommand */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("input_interface.msg._enable_command");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "EnableCommand");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  input_interface__msg__EnableCommand * ros_message = (input_interface__msg__EnableCommand *)raw_ros_message;
  {  // session
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->session);
    {
      int rc = PyObject_SetAttrString(_pymessage, "session", field);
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
  {  // swerve_epoch
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->swerve_epoch);
    {
      int rc = PyObject_SetAttrString(_pymessage, "swerve_epoch", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // gimbal_epoch
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->gimbal_epoch);
    {
      int rc = PyObject_SetAttrString(_pymessage, "gimbal_epoch", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // arm_epoch
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->arm_epoch);
    {
      int rc = PyObject_SetAttrString(_pymessage, "arm_epoch", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // gantry_epoch
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->gantry_epoch);
    {
      int rc = PyObject_SetAttrString(_pymessage, "gantry_epoch", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}
