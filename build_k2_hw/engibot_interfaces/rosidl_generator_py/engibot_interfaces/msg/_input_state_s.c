// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from engibot_interfaces:msg/InputState.idl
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
#include "engibot_interfaces/msg/detail/input_state__struct.h"
#include "engibot_interfaces/msg/detail/input_state__functions.h"

#include "rosidl_runtime_c/string.h"
#include "rosidl_runtime_c/string_functions.h"

ROSIDL_GENERATOR_C_IMPORT
bool std_msgs__msg__header__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * std_msgs__msg__header__convert_to_py(void * raw_ros_message);

ROSIDL_GENERATOR_C_EXPORT
bool engibot_interfaces__msg__input_state__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[47];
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
    assert(strncmp("engibot_interfaces.msg._input_state.InputState", full_classname_dest, 46) == 0);
  }
  engibot_interfaces__msg__InputState * ros_message = _ros_message;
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
  {  // is_online
    PyObject * field = PyObject_GetAttrString(_pymsg, "is_online");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->is_online = (Py_True == field);
    Py_DECREF(field);
  }
  {  // stream_session
    PyObject * field = PyObject_GetAttrString(_pymsg, "stream_session");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->stream_session = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // packet_sequence
    PyObject * field = PyObject_GetAttrString(_pymsg, "packet_sequence");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->packet_sequence = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // disconnect_seq
    PyObject * field = PyObject_GetAttrString(_pymsg, "disconnect_seq");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->disconnect_seq = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // buttons
    PyObject * field = PyObject_GetAttrString(_pymsg, "buttons");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->buttons = (uint16_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // left_trigger
    PyObject * field = PyObject_GetAttrString(_pymsg, "left_trigger");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->left_trigger = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // right_trigger
    PyObject * field = PyObject_GetAttrString(_pymsg, "right_trigger");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->right_trigger = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // left_stick_x
    PyObject * field = PyObject_GetAttrString(_pymsg, "left_stick_x");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->left_stick_x = (int16_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // left_stick_y
    PyObject * field = PyObject_GetAttrString(_pymsg, "left_stick_y");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->left_stick_y = (int16_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // right_stick_x
    PyObject * field = PyObject_GetAttrString(_pymsg, "right_stick_x");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->right_stick_x = (int16_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // right_stick_y
    PyObject * field = PyObject_GetAttrString(_pymsg, "right_stick_y");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->right_stick_y = (int16_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // sa
    PyObject * field = PyObject_GetAttrString(_pymsg, "sa");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->sa = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // sb
    PyObject * field = PyObject_GetAttrString(_pymsg, "sb");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->sb = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // sc
    PyObject * field = PyObject_GetAttrString(_pymsg, "sc");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->sc = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // sd
    PyObject * field = PyObject_GetAttrString(_pymsg, "sd");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->sd = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * engibot_interfaces__msg__input_state__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of InputState */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("engibot_interfaces.msg._input_state");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "InputState");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  engibot_interfaces__msg__InputState * ros_message = (engibot_interfaces__msg__InputState *)raw_ros_message;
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
  {  // is_online
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->is_online ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "is_online", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // stream_session
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->stream_session);
    {
      int rc = PyObject_SetAttrString(_pymessage, "stream_session", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // packet_sequence
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->packet_sequence);
    {
      int rc = PyObject_SetAttrString(_pymessage, "packet_sequence", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // disconnect_seq
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->disconnect_seq);
    {
      int rc = PyObject_SetAttrString(_pymessage, "disconnect_seq", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // buttons
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->buttons);
    {
      int rc = PyObject_SetAttrString(_pymessage, "buttons", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // left_trigger
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->left_trigger);
    {
      int rc = PyObject_SetAttrString(_pymessage, "left_trigger", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // right_trigger
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->right_trigger);
    {
      int rc = PyObject_SetAttrString(_pymessage, "right_trigger", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // left_stick_x
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->left_stick_x);
    {
      int rc = PyObject_SetAttrString(_pymessage, "left_stick_x", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // left_stick_y
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->left_stick_y);
    {
      int rc = PyObject_SetAttrString(_pymessage, "left_stick_y", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // right_stick_x
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->right_stick_x);
    {
      int rc = PyObject_SetAttrString(_pymessage, "right_stick_x", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // right_stick_y
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->right_stick_y);
    {
      int rc = PyObject_SetAttrString(_pymessage, "right_stick_y", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // sa
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->sa);
    {
      int rc = PyObject_SetAttrString(_pymessage, "sa", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // sb
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->sb);
    {
      int rc = PyObject_SetAttrString(_pymessage, "sb", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // sc
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->sc);
    {
      int rc = PyObject_SetAttrString(_pymessage, "sc", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // sd
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->sd);
    {
      int rc = PyObject_SetAttrString(_pymessage, "sd", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}
