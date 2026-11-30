from std_srvs.srv import SetBool

from goto.node_utils import node_runner
from goto.node_utils.node_wrapper import NodeWrapper
from goto.state.mission_state import State


class StartupNode(NodeWrapper):
    def __init__(self):
        super().__init__("startup", self._setup_channels)

        self.active_states = frozenset({State.STARTUP})

    def _setup_channels(self, *args, **kwargs):
        self.hotspot_client = self.node.create_client(SetBool, "hotspot/enable")
        self._hotspot_timer = self.node.create_timer(1.0, self._start_hotspot_when_ready)

    def _start_hotspot_when_ready(self) -> None:
        if not self.hotspot_client.service_is_ready():
            return

        self._hotspot_timer.cancel()
        future = self.hotspot_client.call_async(SetBool.Request(data=True))
        future.add_done_callback(self._on_hotspot_response)

    def _on_hotspot_response(self, future) -> None:
        response = future.result()
        if not response.success:
            self.node.get_logger().error(f"Hotspot failed: {response.message}")


def main():
    node_runner.run_node(lambda: StartupNode())


if __name__ == "__main__":
    main()
