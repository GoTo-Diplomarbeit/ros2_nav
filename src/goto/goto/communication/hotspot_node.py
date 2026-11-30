from rclpy.service import SrvTypeRequest, SrvTypeResponse
from std_srvs.srv import SetBool

from goto.communication import hotspot_backend
from goto.node_utils import node_runner
from goto.node_utils.node_wrapper import NodeWrapper


class HotspotNode(NodeWrapper):
    def __init__(self):
        super().__init__("hotspot_node", self._setup_channels)

    def _setup_channels(self) -> None:
        self.node.create_service(SetBool, "hotspot/enable", self._set_hotspot_state)
        self.node.get_logger().info("Hotspot service ready")

        # TODO (distance, later): Create the Float32 publisher and the timer here.

    def _set_hotspot_state(self, hotspot_state: SrvTypeRequest, response: SrvTypeResponse) -> SrvTypeResponse:
        try:
            # Only change the state if the hotspot is not already in the requested state
            if hotspot_state.data != hotspot_backend.hotspot_active():
                if hotspot_state.data:
                    hotspot_backend.hotspot_start()
                else:
                    hotspot_backend.hotspot_stop()

            response.success = True
            response.message = "ok"
        except Exception as e:
            # Log and return the error message
            self.node.get_logger().error(f"Hotspot error: {e}")
            response.success = False
            response.message = str(e)
        return response

    def destroy_node(self) -> None:
        # Disable the hotspot when the node gets destroyed
        self._set_hotspot_state(SetBool.Request(data=False), SetBool.Response())

        # Destroy the node
        self.node.destroy_node()


def main():
    node_runner.run_node(lambda: HotspotNode())


if __name__ == "__main__":
    main()
