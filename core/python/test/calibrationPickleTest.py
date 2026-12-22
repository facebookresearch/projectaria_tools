# Copyright (c) Meta Platforms, Inc. and affiliates.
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

import dataclasses
import hashlib
import io
import itertools
import json
import math
import os
import pickle
import unittest
from collections.abc import Iterator

import numpy as np
from projectaria_tools.core import calibration, data_provider
from projectaria_tools.core.sophus import SE3

vrs_filepath_list = [
    os.path.join(os.getenv("TEST_FOLDER"), "aria_unit_test_sequence_calib.vrs"),
    os.path.join(os.getenv("TEST_FOLDER_GEN2"), "aria_gen2_unit_test_sequence.vrs"),
]

# The calibrations of `vrs_filepath_list` with placeholder camera serial numbers, pickled by a
# release that writes the 9-field `DeviceCalibration` state, with the SHA-256 of each file.
# They were written with NumPy 2, whose arrays pickle as `numpy._core.numeric` functions that no
# NumPy 1 release has, so the tests that read them need NumPy 2 and do not check readers that
# use NumPy 1. To regenerate them, build projectaria_tools from the parent of the commit that
# added them and run, for each recording:
#     calib = data_provider.create_vrs_data_provider(vrs_filepath).get_device_calibration()
#     state = calib.__getstate__()
#     cameras = {}
#     for label, camera in state[0].items():
#         camera_state = list(camera.__getstate__())
#         camera_state[CAMERA_SERIAL_INDEX] = placeholder_serial(label)
#         cameras[label] = calibration.CameraCalibration.__new__(calibration.CameraCalibration)
#         cameras[label].__setstate__(tuple(camera_state))
#     sanitized = calibration.DeviceCalibration.__new__(calibration.DeviceCalibration)
#     sanitized.__setstate__((cameras, *state[1:]))
#     with open(pickle_filepath, "wb") as f:
#         pickle.dump(sanitized, f, protocol=5)
nine_field_pickles = [
    (
        os.path.join(
            os.getenv("TEST_FOLDER"),
            "aria_unit_test_sequence_calib_device_calibration.pickle",
        ),
        "72df0f8cca8c06925eb5f1cbc04e69190cb8e6b6fd8a759ffdd600acab5d1e4c",
    ),
    (
        os.path.join(
            os.getenv("TEST_FOLDER_GEN2"),
            "aria_gen2_unit_test_sequence_device_calibration.pickle",
        ),
        "2e7292b8e50270ab4d3be3d7c467f9c934f5f62a904314bf5e3a8f2aa4d89ca4",
    ),
]

requires_numpy_2 = unittest.skipIf(
    np.lib.NumpyVersion(np.__version__) < "2.0.0",
    "The fixtures in `nine_field_pickles` were pickled with NumPy 2.",
)

# The index of the serial number in a `CameraCalibration` state.
CAMERA_SERIAL_INDEX = 7


def placeholder_serial(label: str) -> str:
    """The serial number of the camera `label` in the fixtures in `nine_field_pickles`."""
    return f"placeholder-{label}"


def with_placeholder_camera_serials(calib_json: dict) -> dict:
    """`calib_json`, a calibration exported to JSON, with the camera serial numbers of the
    fixtures in `nine_field_pickles`.
    """
    for camera in calib_json["CameraCalibrations"]:
        camera["SerialNumber"] = placeholder_serial(camera["Label"])
    return calib_json


# The header of the CAD pose CSV that a `DeviceCadExtrinsics` state without a device version holds.
CAD_CSV_HEADER = (
    "label,trans_x,trans_y,trans_z,YAxis_x,YAxis_y,YAxis_z,ZAxis_x,ZAxis_y,ZAxis_z\n"
)


def read_verified_fixture(filepath: str, sha256: str) -> bytes:
    """The bytes of `filepath`. Raises if they do not match `sha256`, so a changed file is not
    unpickled.
    """
    with open(filepath, "rb") as f:
        data = f.read()
    if hashlib.sha256(data).hexdigest() != sha256:
        raise ValueError(f"{filepath} does not have the SHA-256 {sha256}")
    return data


class RecordedState:
    """Takes the place of a projectaria_tools class when unpickling and keeps its state."""

    def __setstate__(self, state) -> None:
        self.state = state


class StateRecordingUnpickler(pickle.Unpickler):
    def find_class(self, module: str, name: str) -> type:
        if module.startswith("_core_pybinds."):
            return type(
                name.rpartition(".")[2],
                (RecordedState,),
                {"__module__": module, "__qualname__": name},
            )
        return super().find_class(module, name)


@dataclasses.dataclass(frozen=True)
class PickledObject:
    """A projectaria_tools object in a tree from `pickled_state`, with the module and qualified
    name that a reader looks its class up by.
    """

    module: str
    qualified_name: str
    state: object


@dataclasses.dataclass(frozen=True)
class PickledSequence:
    """A tuple, list or array in a tree from `pickled_state`. `type_name` is what a reader checks:
    "tuple", "list", or "ndarray" with the dtype and shape. An array's `items` are flattened.
    """

    type_name: str
    items: list[object]


def pickled_state(data: bytes) -> object:
    """The state tree that `data` holds, without running any projectaria_tools reader."""

    def to_tree(value: object) -> object:
        if isinstance(value, RecordedState):
            return PickledObject(
                type(value).__module__, type(value).__qualname__, to_tree(value.state)
            )
        if isinstance(value, (tuple, list)):
            return PickledSequence(
                type(value).__name__, [to_tree(item) for item in value]
            )
        if isinstance(value, dict):
            return {key: to_tree(item) for key, item in value.items()}
        if isinstance(value, np.ndarray):
            return PickledSequence(
                f"ndarray {value.dtype.str} {value.shape}", value.reshape(-1).tolist()
            )
        return value

    return to_tree(StateRecordingUnpickler(io.BytesIO(data)).load())


def with_placeholder_serials(tree: object) -> object:
    """`tree`, from `pickled_state`, with the camera serial numbers of the fixtures in
    `nine_field_pickles`. A `CameraCalibration` state that is not a sequence with a string
    serial number is left unchanged, so that `first_difference` reports it.
    """
    if isinstance(tree, PickledObject):
        state = with_placeholder_serials(tree.state)
        if (
            tree.qualified_name == "CameraCalibration"
            and isinstance(state, PickledSequence)
            and len(state.items) > CAMERA_SERIAL_INDEX
            and isinstance(state.items[CAMERA_SERIAL_INDEX], str)
        ):
            items = list(state.items)
            items[CAMERA_SERIAL_INDEX] = placeholder_serial(items[0])
            state = PickledSequence(state.type_name, items)
        return PickledObject(tree.module, tree.qualified_name, state)
    if isinstance(tree, PickledSequence):
        return PickledSequence(
            tree.type_name, [with_placeholder_serials(item) for item in tree.items]
        )
    if isinstance(tree, dict):
        return {key: with_placeholder_serials(item) for key, item in tree.items()}
    return tree


# A build with another compiler, such as a public wheel, derives some floats of the same
# recording a few units in the last place away from the build that wrote the fixtures, for
# example a normalized quaternion or an inverted rectification matrix.
FIXTURE_FLOAT_TOLERANCE = 1e-14


def leaves(tree: object, path: str = "") -> Iterator[tuple[str, object]]:
    """Each leaf of a state or JSON tree with its path, after the class module, type, length or
    keys of its parent.
    """
    if isinstance(tree, PickledObject):
        path = f"{path}/{tree.qualified_name}"
        yield f"{path}.module", tree.module
        yield from leaves(tree.state, path)
    elif isinstance(tree, PickledSequence):
        yield f"{path}.type", tree.type_name
        yield from leaves(tree.items, path)
    elif isinstance(tree, list):
        yield f"{path}.len", len(tree)
        for index, item in enumerate(tree):
            yield from leaves(item, f"{path}[{index}]")
    elif isinstance(tree, dict):
        yield f"{path}.keys", sorted(tree)
        for key in sorted(tree):
            yield from leaves(tree[key], f"{path}[{key!r}]")
    else:
        yield path, tree


def shown_leaf(path: str | None, leaf: object) -> str:
    """`leaf` as a difference shows it. A string value, such as a serial number, is not shown."""
    if isinstance(leaf, str) and not (path or "").endswith((".module", ".type")):
        return "a string"
    return repr(leaf)


def first_difference(got: object, want: object) -> str | None:
    """The first leaf where two trees differ, or None. Paths, class modules and qualified names,
    container and array types, lengths, keys, leaf types and non-floating-point leaves must be
    equal; floating-point leaves must agree to `FIXTURE_FLOAT_TOLERANCE`.
    """
    for (got_path, got_leaf), (want_path, want_leaf) in itertools.zip_longest(
        leaves(got), leaves(want), fillvalue=(None, None)
    ):
        got_shown = shown_leaf(got_path, got_leaf)
        want_shown = shown_leaf(want_path, want_leaf)
        if got_path != want_path or type(got_leaf) is not type(want_leaf):
            return f"{got_path} = {got_shown}, expected {want_path} = {want_shown}"
        if isinstance(got_leaf, (float, np.floating)):
            equal = math.isclose(
                got_leaf,
                want_leaf,
                rel_tol=FIXTURE_FLOAT_TOLERANCE,
                abs_tol=FIXTURE_FLOAT_TOLERANCE,
            )
        else:
            equal = got_leaf == want_leaf
        if not equal:
            return f"{got_path} = {got_shown}, expected {want_shown}"
    return None


class CalibrationPickleTests(unittest.TestCase):
    def test_device_calibration_without_device_version(self) -> None:
        calib = calibration.DeviceCalibration(
            device_cad_extrinsics=calibration.DeviceCadExtrinsics(),
            origin_label="cam1",
            device_version=calibration.DeviceVersion.NotValid,
        )

        unpickled = pickle.loads(pickle.dumps(calib))

        assert unpickled.get_device_version() == calibration.DeviceVersion.NotValid
        assert unpickled.get_origin_label() == "cam1"

    def test_device_calibration_keeps_device_class(self) -> None:
        calib = calibration.device_calibration_from_json_string(
            json.dumps(
                {
                    "DeviceClassInfo": {
                        "DeviceClass": "CustomCameraRig",
                        "BuildVersion": "",
                    },
                    "OriginSpecification": {"Type": "Custom", "ChildLabel": "cam1"},
                }
            )
        )
        assert calib is not None
        # The native JSON conversion builds no CAD for a device class without a built-in CAD.
        cad_state = calib.__getstate__()[5].__getstate__()
        assert cad_state == (
            calibration.DeviceVersion.NotValid,
            "",
            "cam1",
            CAD_CSV_HEADER,
        )

        unpickled = pickle.loads(pickle.dumps(calib))

        assert unpickled.__getstate__()[5].__getstate__() == cad_state
        assert unpickled.get_device_version_name() == "CustomCameraRig"
        assert calibration.device_calibration_to_json_string(
            unpickled
        ) == calibration.device_calibration_to_json_string(calib)

    @requires_numpy_2
    def test_device_calibration_reads_nine_field_pickle(self) -> None:
        for vrs_filepath, (pickle_filepath, sha256) in zip(
            vrs_filepath_list, nine_field_pickles, strict=True
        ):
            calib = data_provider.create_vrs_data_provider(
                vrs_filepath
            ).get_device_calibration()
            unpickled = pickle.loads(read_verified_fixture(pickle_filepath, sha256))

            assert unpickled.get_device_version() == calib.get_device_version()
            assert unpickled.get_device_subtype() == calib.get_device_subtype()
            assert unpickled.get_origin_label() == calib.get_origin_label()
            assert unpickled.get_device_version_name() == ""
            difference = first_difference(
                json.loads(calibration.device_calibration_to_json_string(unpickled)),
                with_placeholder_camera_serials(
                    json.loads(calibration.device_calibration_to_json_string(calib))
                ),
            )
            assert difference is None, (
                f"{os.path.basename(vrs_filepath)} JSON {difference}"
            )
            assert unpickled.get_all_labels() == calib.get_all_labels()
            for label in calib.get_all_labels():
                cad_pose = calib.get_transform_device_sensor(label, True)
                unpickled_cad_pose = unpickled.get_transform_device_sensor(label, True)
                assert (cad_pose is None) == (unpickled_cad_pose is None), label
                if cad_pose is not None:
                    assert np.array_equal(
                        cad_pose.to_matrix(), unpickled_cad_pose.to_matrix()
                    ), label

    @requires_numpy_2
    def test_device_calibration_without_additions_writes_nine_field_pickle(
        self,
    ) -> None:
        # Releases with the 9-field state load the pickles in `nine_field_pickles`.
        # A calibration with no user CPF and no device class beyond its device version must
        # write the same state, field for field, so that they load its pickle too. The camera
        # serial numbers of the recordings are replaced by the placeholders of the fixtures.
        # Fields that are floats need only agree to `FIXTURE_FLOAT_TOLERANCE`.
        for vrs_filepath, (pickle_filepath, sha256) in zip(
            vrs_filepath_list, nine_field_pickles, strict=True
        ):
            nine_field_pickle = read_verified_fixture(pickle_filepath, sha256)
            from_vrs = data_provider.create_vrs_data_provider(
                vrs_filepath
            ).get_device_calibration()
            from_pickle = pickle.loads(nine_field_pickle)
            assert from_vrs.get_device_version_name() != ""
            assert from_pickle.get_device_version_name() == ""
            nine_field_state = pickled_state(nine_field_pickle)
            assert isinstance(nine_field_state, PickledObject)
            assert isinstance(nine_field_state.state, PickledSequence)
            assert len(nine_field_state.state.items) == 9

            for source, state in (
                (
                    "VRS",
                    with_placeholder_serials(pickled_state(pickle.dumps(from_vrs))),
                ),
                ("fixture", pickled_state(pickle.dumps(from_pickle))),
            ):
                difference = first_difference(state, nine_field_state)
                assert difference is None, (
                    f"{os.path.basename(vrs_filepath)} from {source}: {difference}"
                )

    def test_state_comparison_keeps_wire_types(self) -> None:
        def state(value: object) -> object:
            return pickled_state(pickle.dumps(value))

        reference = state((1.0, [2], np.zeros(3)))
        assert (
            first_difference(state((1.0 + 1e-15, [2], np.zeros(3))), reference) is None
        )
        for changed in [
            [1.0, [2], np.zeros(3)],
            (1.0, (2,), np.zeros(3)),
            (1.0, [2], [0.0, 0.0, 0.0]),
            (1.0, [2], np.zeros(3, dtype=np.float32)),
            (1.0, [2], np.zeros((3, 1))),
            (1.0, [2.0], np.zeros(3)),
            (1.0, [3], np.zeros(3)),
        ]:
            assert first_difference(state(changed), reference) is not None, changed

    def test_state_comparison_does_not_show_strings(self) -> None:
        reference = pickled_state(pickle.dumps(("serial-1", 1.0)))
        for changed in [("serial-2", 1.0), (2, 1.0)]:
            difference = first_difference(
                pickled_state(pickle.dumps(changed)), reference
            )
            assert difference is not None, changed
            assert "serial" not in difference, difference

    def test_state_comparison_keeps_class_identity(self) -> None:
        def state(module: str, qualified_name: str) -> object:
            # A pickle of an object of a class that need not exist, with the state 1.
            return pickled_state(
                pickle.PROTO
                + bytes([2])
                + pickle.GLOBAL
                + f"{module}\n{qualified_name}\n".encode()
                + pickle.EMPTY_TUPLE
                + pickle.NEWOBJ
                + pickle.BININT1
                + bytes([1])
                + pickle.BUILD
                + pickle.STOP
            )

        reference = state("_core_pybinds.sophus", "SE3")
        assert first_difference(state("_core_pybinds.sophus", "SE3"), reference) is None
        for changed in [
            ("_core_pybinds.calibration", "SE3"),
            ("_core_pybinds.sophus", "SO3"),
            ("_core_pybinds.sophus", "Outer.SE3"),
        ]:
            assert first_difference(state(*changed), reference) is not None, changed

    def test_placeholder_serials_leave_a_malformed_camera_state_to_the_comparison(
        self,
    ) -> None:
        def camera(state: object) -> PickledObject:
            return PickledObject(
                "_core_pybinds.calibration", "CameraCalibration", state
            )

        label = "camera-rgb"
        fields_before_serial = [label, *range(1, CAMERA_SERIAL_INDEX)]
        reference = camera(
            PickledSequence("tuple", [*fields_before_serial, placeholder_serial(label)])
        )
        with_serial = camera(PickledSequence("tuple", [*fields_before_serial, "s-1"]))
        assert (
            first_difference(with_placeholder_serials(with_serial), reference) is None
        )

        for malformed, expected_difference in [
            (
                camera(PickledSequence("tuple", fields_before_serial)),
                "/CameraCalibration.len = 7, expected 8",
            ),
            (
                camera(1),
                "/CameraCalibration = 1, expected /CameraCalibration.type = 'tuple'",
            ),
        ]:
            assert with_placeholder_serials(malformed) == malformed
            assert (
                first_difference(with_placeholder_serials(malformed), reference)
                == expected_difference
            )

    def test_device_calibration_keeps_user_cpf_with_a_built_in_device_version(
        self,
    ) -> None:
        calib = data_provider.create_vrs_data_provider(
            vrs_filepath_list[0]
        ).get_device_calibration()
        # A quarter turn about z and an offset, which the Gen1 CAD CPF does not have.
        user_T_Device_Cpf = SE3.from_matrix(
            np.array(
                [
                    [0.0, -1.0, 0.0, 0.03],
                    [1.0, 0.0, 0.0, 0.02],
                    [0.0, 0.0, 1.0, -0.01],
                    [0.0, 0.0, 0.0, 1.0],
                ]
            )
        )
        with_user_cpf = calibration.DeviceCalibration.__new__(
            calibration.DeviceCalibration
        )
        with_user_cpf.__setstate__(calib.__getstate__() + (user_T_Device_Cpf, ""))
        assert with_user_cpf.get_device_version() == calibration.DeviceVersion.Gen1
        assert not np.allclose(
            with_user_cpf.get_transform_device_cpf(
                calibration.CpfType.CadBased
            ).to_matrix(),
            user_T_Device_Cpf.to_matrix(),
        )

        restored = pickle.loads(pickle.dumps(with_user_cpf))

        np.testing.assert_allclose(
            restored.get_transform_device_cpf(
                calibration.CpfType.UserBased
            ).to_matrix(),
            user_T_Device_Cpf.to_matrix(),
            rtol=0,
            atol=1e-12,
        )

    def test_cad_extrinsics_with_simulated_subtype(self) -> None:
        cad = calibration.DeviceCadExtrinsics(
            calibration.DeviceVersion.NotValid, "SimulatedDevice", "camera-slam-left"
        )

        unpickled = pickle.loads(pickle.dumps(cad))

        assert unpickled.__getstate__() == cad.__getstate__()
        assert unpickled.__getstate__()[1] == "SimulatedDevice"

    def test_cad_extrinsics_reads_a_pose_state_only_if_every_row_is_a_pose(
        self,
    ) -> None:
        header = CAD_CSV_HEADER
        origin_row = "cam1,0,0,0,0,1,0,0,0,1\n"
        other_row = "cam2,1,2,3,0,1,0,0,0,1\n"
        not_valid = calibration.DeviceVersion.NotValid

        def restore(state: tuple) -> calibration.DeviceCadExtrinsics:
            cad = calibration.DeviceCadExtrinsics.__new__(
                calibration.DeviceCadExtrinsics
            )
            cad.__setstate__(state)
            return cad

        def labels(cad: calibration.DeviceCadExtrinsics) -> list[str]:
            return sorted(
                row.split(",")[0] for row in cad.__getstate__()[3].splitlines()[1:]
            )

        no_poses = (not_valid, "", "cam1", header)
        assert restore(no_poses).__getstate__() == no_poses
        assert labels(
            restore((not_valid, "", "cam1", header + origin_row + other_row))
        ) == ["cam1", "cam2"]

        for state in [
            (calibration.DeviceVersion.Gen1, "", "cam1", header + origin_row),
            (not_valid, "DVT-S", "cam1", header + origin_row),
            (not_valid, "", "cam1", origin_row + other_row),
            (not_valid, "", "cam1", header + origin_row + origin_row),
            (not_valid, "", "cam1", header + origin_row + "cam2,1,2,3\n"),
            (not_valid, "", "cam1", header + origin_row + "\n"),
        ]:
            with self.assertRaises(RuntimeError, msg=str(state)):
                restore(state)

    def test_device_calibration_keeps_explicit_cad_poses(self) -> None:
        # cam2 is a quarter turn about z and an offset away from the origin cam1.
        cad = calibration.DeviceCadExtrinsics.__new__(calibration.DeviceCadExtrinsics)
        cad.__setstate__(
            (
                calibration.DeviceVersion.NotValid,
                "",
                "cam1",
                CAD_CSV_HEADER
                + "cam1,0,0,0,0,1,0,0,0,1\n"
                + "cam2,0.03,0.02,-0.01,-1,0,0,0,0,1\n",
            )
        )
        calib = calibration.DeviceCalibration(
            device_cad_extrinsics=cad,
            origin_label="cam1",
            device_version=calibration.DeviceVersion.NotValid,
        )

        restored = pickle.loads(pickle.dumps(calib))

        np.testing.assert_allclose(
            restored.get_transform_device_sensor(
                "cam2", get_cad_value=True
            ).to_matrix(),
            np.array(
                [
                    [0.0, -1.0, 0.0, 0.03],
                    [1.0, 0.0, 0.0, 0.02],
                    [0.0, 0.0, 1.0, -0.01],
                    [0.0, 0.0, 0.0, 1.0],
                ]
            ),
            rtol=0,
            atol=1e-12,
        )
