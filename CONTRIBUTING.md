# Contributing

Any contribution that you make to this repository will be under the Apache 2 License,
as dictated by that [license](http://www.apache.org/licenses/LICENSE-2.0.html):

~~~
5. Submission of Contributions. Unless You explicitly state otherwise,
   any Contribution intentionally submitted for inclusion in the Work
   by You to the Licensor shall be under the terms and conditions of
   this License, without any additional terms or conditions.
   Notwithstanding the above, nothing herein shall supersede or modify
   the terms of any separate license agreement you may have executed
   with Licensor regarding such Contributions.
~~~

## Before a pull request

Build the packages and run their tests, which include the ROS 2 linters (cpplint and
uncrustify with 100-column lines, lint_cmake, xmllint, flake8, pep257, copyright):

```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test
colcon test-result --verbose
```

To format the C++ code as uncrustify wants it:

```bash
ament_uncrustify --reformat gz_sensors_rosidl_buffer gz_sensors_rosidl_buffer_tools
```

The CI builds and tests the `cpu` mode only (its runners have no GPU): a change to the
`gpu` mode, the nvJPEG encoder or the GPU cloudini encoder needs a build with `cuda_buffer`
(or `qc_buffer`) and a run of the tests and the example on a machine with that accelerator;
say in the pull request what you ran. The [README](README.md#build) has the build
instructions and what the tests cover.
