python
import sys
import warnings
warnings.filterwarnings("ignore", message="invalid escape sequence")
sys.path.insert(0, "D:/2026/robotcontrolAlgorithm/stl_learning/src/extend/gtsam/gtsam/3rdparty/Eigen/debug/gdb")
from printers import register_eigen_printers
register_eigen_printers(None)
print("[Eigen pretty-printer] loaded successfully")
end
