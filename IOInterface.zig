//! Re-export of the source device and endpoint interface.
const IoInterface = @import("src/IoInterface.zig");

pub const Access = IoInterface.Access;
pub const Selection = IoInterface.Selection;
pub const MessageConfig = IoInterface.MessageConfig;
pub const Direction = IoInterface.Direction;
pub const Binary = IoInterface.Binary;
pub const Schema = IoInterface.Schema;
pub const RawProtocol = IoInterface.RawProtocol;
pub const RoboticsProtocol = IoInterface.RoboticsProtocol;
pub const Endpoint = IoInterface.Endpoint;
pub const PacketSlot = IoInterface.PacketSlot;
pub const LocalChannel = IoInterface.LocalChannel;
pub const UdpChannel = IoInterface.UdpChannel;
pub const StreamChannel = IoInterface.StreamChannel;
pub const SerialChannel = IoInterface.SerialChannel;
pub const AnyChannel = IoInterface.AnyChannel;
pub const Camera = IoInterface.Camera;
pub const Motor = IoInterface.Motor;
