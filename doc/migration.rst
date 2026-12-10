:github_url: https://github.com/ros-controls/control_toolbox/blob/{REPOS_FILE_BRANCH}/doc/migration.rst

Migration Guides: Jazzy to Lyrical
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
This list summarizes important changes between Jazzy (previous) and Lyrical (current) releases, where changes to user code might be necessary.

Pid/PidROS
***********************************************************
* The parameters ``antiwindup``, ``i_clamp_max``, and ``i_clamp_min`` have been removed. The anti-windup behavior is now configured via the ``AntiWindupStrategy`` enum. (`#298 <https://github.com/ros-controls/control_toolbox/pull/298>`_).
* The constructors of ``PidROS`` have changed and ``prefix_is_for_params`` argument has been deprecated. Use explicit parameter and topic prefix instead (`#431 <https://github.com/ros-controls/control_toolbox/pull/431>`_).
* ``AntiWindupStrategy::print()``, ``Pid::Gains::print()``, and ``Sinusoid::debug()`` have been deprecated in favor of ``string()`` so callers can format and log through ROS logging instead of ``std::cout``.
* ``Pid::set_gains()`` and ``Pid::compute_command()`` no longer write directly to ``std::cerr``. Use the ``Pid::set_gains(..., std::string & error_msg)`` overloads or ``PidROS`` for ROS logging.
