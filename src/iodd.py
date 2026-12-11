"""Parse the IODD XML. Nothing about the gripper is hard-coded: bit offsets,
subindices, parameter indexes, access rights, defaults and bit widths all come
from the XML."""
import xml.etree.ElementTree as ET
from dataclasses import dataclass

NS = {"i": "http://www.io-link.com/IODD/2010/10"}
# IO-Link standard index of V_SystemCommand (ISO/IEC 61131-9 / IO-Link spec). The IODD only
# *references* this standard variable, so its index is the one constant not found in the XML.
STD_SYSTEM_COMMAND_INDEX = 2


@dataclass
class Param:
    name: str
    index: int
    access: str      # "ro" | "rw"
    default: int
    bits: int


@dataclass
class Iodd:
    device: str
    pd_in: dict      # item name -> bit offset (ProcessDataIn, gripper -> master)
    pd_out: dict     # item name -> bit offset (ProcessDataOut, master -> gripper)
    pd_in_bits: int
    pd_out_bits: int
    params: dict     # name -> Param
    restore_cmd: int  # SystemCommand value that restores factory defaults

    def param_name(self, key):
        """Resolve a parameter name or numeric index (as str/int) to a name."""
        if str(key) in self.params:
            return str(key)
        for p in self.params.values():
            if str(p.index) == str(key):
                return p.name
        if str(key) in ("SystemCommand", str(STD_SYSTEM_COMMAND_INDEX)):
            return "SystemCommand"
        return None


def _record(root, tag):
    pd = root.find(f".//i:{tag}", NS)
    items = {}
    for ri in pd.iterfind(".//i:RecordItem", NS):
        # item identifier = text id without the "TI_" prefix, e.g. TI_CmdClose -> CmdClose
        items[ri.find("i:Name", NS).get("textId").removeprefix("TI_")] = int(ri.get("bitOffset"))
    return items, int(pd.get("bitLength"))


def load(path):
    r = ET.parse(path).getroot()
    pd_in, in_bits = _record(r, "ProcessDataIn")
    pd_out, out_bits = _record(r, "ProcessDataOut")
    params = {}
    for v in r.iterfind(".//i:VariableCollection/i:Variable", NS):
        name = v.get("id").removeprefix("V_")
        bits = int(v.find("i:Datatype", NS).get("bitLength"))
        params[name] = Param(name, int(v.get("index")), v.get("accessRights"),
                             int(v.get("defaultValue", 0)), bits)
    btn = r.find(".//i:VariableRef[@variableId='V_SystemCommand']/i:Button", NS)
    return Iodd(r.find(".//i:DeviceName", NS).get("textId"), pd_in, pd_out, in_bits, out_bits,
                params, int(btn.get("buttonValue")) if btn is not None else -1)
