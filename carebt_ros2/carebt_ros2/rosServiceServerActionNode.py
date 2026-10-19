# Copyright 2022 Andreas Steck (steck.andi@gmail.com)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from typing import TYPE_CHECKING

from carebt.actionNode import ActionNode
from carebt.nodeStatus import NodeStatus


if TYPE_CHECKING:
    from carebt.behaviorTreeRunner import BehaviorTreeRunner  # pragma: no cover


class RosServiceServerActionNode(ActionNode):
    def __init__(self,
                 bt_runner: 'BehaviorTreeRunner',
                 service_type,
                 service_name: str,
                 params: str = None):
        super().__init__(bt_runner, params)
        # use RosClientManager to avoid InvalidHandle when node is cleared
        # while callback is still running
        self.__client_manager = bt_runner.node.client_manager
        self.__service_token = self.__client_manager.register_service_server(
            service_type, service_name, self.service_callback
        )

    def on_tick(self) -> None:
        self.set_status(NodeStatus.SUSPENDED)

    def _internal_on_delete(self) -> None:
        self.__client_manager.unregister_service_server(self.__service_token)
        super()._internal_on_delete()

    def service_callback(self, request, response):
        pass
