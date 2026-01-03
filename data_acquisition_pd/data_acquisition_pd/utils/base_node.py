import rclpy
from rclpy.node import Node
import yaml
from .string_to_msg import STRING_MSG_TYPE_TO_TYPE


class BaseNode(Node):
    def __init__(
        self,
        node_name,
        *,
        context=None,
        cli_args=None,
        namespace=None,
        use_global_arguments=True,
        enable_rosout=True,
        start_parameter_services=True,
        parameter_overrides=None,
        allow_undeclared_parameters=False,
        automatically_declare_parameters_from_overrides=False,
    ):
        super().__init__(
            node_name,
            context=context,
            cli_args=cli_args,
            namespace=namespace,
            use_global_arguments=use_global_arguments,
            enable_rosout=enable_rosout,
            start_parameter_services=start_parameter_services,
            parameter_overrides=parameter_overrides,
            allow_undeclared_parameters=allow_undeclared_parameters,
            automatically_declare_parameters_from_overrides=automatically_declare_parameters_from_overrides,
        )
        self._logger = self.get_logger()
        self.__load_parameters__()
        self.config: dict = None
        self.subscribers = []  # Store subscriptions
        self.callbacks = []  # Store callback functions
        self._dict_store_data = {}
        self.__load_config_file__()
        self.__subscribe_to_topics__()

    def __load_parameters__(self):
        self.declare_parameter("config_file_path", "/config/config_file.yaml")
        self.config_file_path = self.get_parameter("config_file_path").value
        self._logger.info(f"Node Config file path: {self.config_file_path}")

    def __load_config_file__(self):
        try:
            with open(self.config_file_path, "r") as file:
                self.config = yaml.safe_load(file)
                self._logger.info(f"Loaded config file: {self.config_file_path}")
        except FileNotFoundError:
            self._logger.error(f"Error: File '{self.config_file_path}' not found.")
        except yaml.YAMLError as e:
            self._logger.error(f"Error parsing YAML file: {e}")
        except Exception as e:
            self._logger.error(f"Unexpected error: {e}")

    def __subscribe_to_topics__(self):
        if "subscribe_to_topics" not in self.config:
            self._logger.error("No 'subscribe_to_topics' key found in the config file.")
            return

        sub_topics_dict: dict = self.config["subscribe_to_topics"]
        for topic_key, topic_data in sub_topics_dict.items():
            topic_name = topic_data["name"]
            msg_type_str = topic_data["msg_type"]
            dict_key_name = topic_data["key_name"]
            msg_type = STRING_MSG_TYPE_TO_TYPE[msg_type_str]
            def callback(msg, dict_key_name=dict_key_name):
                self._dict_store_data.update({dict_key_name: msg})

            self.callbacks.append(callback)
            sub = self.create_subscription(msg_type, topic_name, callback, 10)
            self._logger.info(f"Subscribed to topic: {topic_name} with type: {msg_type_str}")
            self.subscribers.append(sub)
