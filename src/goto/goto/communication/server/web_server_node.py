from starlette.requests import Request
from starlette.responses import Response

from goto.communication.server.web_server import RouteWrapper, WebServer
from goto.node_utils import node_runner
from goto.node_utils.node_wrapper import NodeWrapper


class WebserverRoute(RouteWrapper):
    def __init__(self):
        # Set route to root
        super().__init__("/")

    async def on_request(self, request: Request) -> Response:
        pass


class WebServerNode(NodeWrapper):
    def __init__(self):
        super().__init__("web_server_node", self._setup_channels)

        # Create a webserver with default port 8000
        web_server = WebServer()

        # Register all routes and websockets
        web_server.register_route()

        # Start the webserver
        web_server.start()

    def _setup_channels(self, *args, **kwargs):
        pass

    def destroy_node(self) -> None:
        # Never leave the robot moving after the node exits
        super().destroy_node()


# Main function - Called when executing file
def main():
    # Run the webserver node
    node_runner.run_node(lambda: WebServerNode())


if __name__ == "__main__":
    main()
