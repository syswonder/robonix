"""Transport adapter for typed arm contracts."""
from google.protobuf.json_format import MessageToDict, ParseDict
from robonix_api import ATLAS
import grpc


def arm_rpc(provider, provider_id, method, arguments):
    import arm_pb2
    contract = "robonix/primitive/arm/"+method
    capability = ATLAS.find_unique_capability(contract_id=contract, provider_id=provider_id, transport="grpc")
    types = {"execute_trajectory": "ExecuteTrajectory", "info": "GetArmInfo", "get_state": "GetArmState", "enable": "Enable", "stop": "Stop",
             "move_pose": "MovePose", "move_joints": "MoveJoints", "solve_ik": "SolveIK"}
    kind = types.get(method, "MotionStatus" if method.endswith("/status") else "CancelMotion")
    request_type = getattr(arm_pb2, kind+"_Request")
    response_type = getattr(arm_pb2, kind+"_Response")
    service = "Robonix"+"".join(part.capitalize() for part in ("primitive/arm/"+method).replace("/", "_").split("_"))
    edge = ATLAS.connect_capability(consumer_id=provider.id, provider_id=provider_id,
                                    contract_id=contract, transport="grpc")
    try:
        with grpc.insecure_channel(edge.endpoint) as channel:
            rpc = channel.unary_unary(f"/robonix.contracts.{service}/{kind}",
                request_serializer=request_type.SerializeToString, response_deserializer=response_type.FromString)
            raw = rpc(ParseDict(arguments, request_type()), timeout=15)
            result = MessageToDict(raw, preserving_proto_field_name=True, always_print_fields_with_no_presence=True)
            if not result["ok"]:
                raise ValueError(result["message"])
            return result["state"] if method == "get_state" else result
    finally:
        edge.close()
