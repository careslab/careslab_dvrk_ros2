# dvrk_assistant_bridge

Virtual assistant bridge to da Vinci and algorithm software for voice and virtual assistants.

After building and sourcing the workspace, run the Python bridge with:

```sh
ros2 run dvrk_assistant_bridge bridge
```

The Python bridge uses different topics and message types from the former C++ bridge.
Its reset and ECM position callbacks are not implemented.
