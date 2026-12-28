# Description: this deployment's intrinsics step — binds the shared implementation (common/steps/intrinsics.py) to the artifact paths.
import paths
from common.steps.intrinsics import IntrinsicsStep as _IntrinsicsStep


class IntrinsicsStep(_IntrinsicsStep):
    paths = paths
