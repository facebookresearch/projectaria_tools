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
from projectaria_tools.core.sensor_data import (
    CombinedFieldId,
    FieldProvenance,
    NeuralBandAccelSample,
    NeuralBandBatch,
    NeuralBandEmgSample,
    NeuralBandGyroSample,
    SensorDataType,
    SingleFieldId,
    TimeDomain,
    TimeQueryOptions,
    TimeSyncMode,
)
from projectaria_tools.core.sophus import SE3
from projectaria_tools.core.stream_id import StreamId

vrs_filepath_list = [
    os.path.join(os.getenv("TEST_FOLDER"), "aria_unit_test_sequence_calib.vrs"),
    os.path.join(os.getenv("TEST_FOLDER_GEN2"), "aria_gen2_unit_test_sequence.vrs"),
]

timecode_vrs_filepath = os.path.join(
    os.getenv("TEST_FOLDER"), "aria_unit_test_timecode_sequence_calib.vrs"
)

# The calibrations of `vrs_filepath_list`, pickled by a release that writes the 9-field
# `DeviceCalibration` state, with the SHA-256 of each file. To regenerate them, build
# projectaria_tools from the parent of the commit that added them and run, for each recording:
#     with open(pickle_filepath, "wb") as f:
#         pickle.dump(
#             data_provider.create_vrs_data_provider(vrs_filepath).get_device_calibration(),
#             f,
#             protocol=5,
#         )
nine_field_pickles = [
    (
        os.path.join(
            os.getenv("TEST_FOLDER"),
            "aria_unit_test_sequence_calib_device_calibration.pickle",
        ),
        "a5ff4489eddf41bd2a7790dab94dcfaf9e7632d8d6f7d1c37315d0c1c74adca3",
    ),
    (
        os.path.join(
            os.getenv("TEST_FOLDER_GEN2"),
            "aria_gen2_unit_test_sequence_device_calibration.pickle",
        ),
        "6c2d974411fcbd8a32f8e00b420aa191bccf51fb574dfcaf49d9312637f4b28c",
    ),
]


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
            return type(name, (RecordedState,), {})
        return super().find_class(module, name)


def pickled_state(data: bytes) -> object:
    """The state tree that `data` holds, without running any projectaria_tools reader."""

    def to_tree(value: object) -> object:
        if isinstance(value, RecordedState):
            return (type(value).__name__, to_tree(value.state))
        if isinstance(value, (tuple, list)):
            return [to_tree(item) for item in value]
        if isinstance(value, dict):
            return {key: to_tree(item) for key, item in value.items()}
        if isinstance(value, np.ndarray):
            return value.tolist()
        return value

    return to_tree(StateRecordingUnpickler(io.BytesIO(data)).load())


# A build with another compiler, such as a public wheel, derives some floats of the same
# recording a few units in the last place away from the build that wrote the fixtures, for
# example a normalized quaternion or an inverted rectification matrix.
FIXTURE_FLOAT_TOLERANCE = 1e-14


def leaves(tree: object, path: str = "") -> Iterator[tuple[str, object]]:
    """Each leaf of a state or JSON tree with its path, after the length or keys of its parent."""
    if isinstance(tree, tuple):  # (class name, state) from `pickled_state`
        yield from leaves(tree[1], f"{path}/{tree[0]}")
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


def first_difference(got: object, want: object) -> str | None:
    """The first leaf where two trees differ, or None. Paths, classes, lengths, keys, types and
    non-float leaves must be equal; floats must agree to `FIXTURE_FLOAT_TOLERANCE`.
    """
    for (got_path, got_leaf), (want_path, want_leaf) in itertools.zip_longest(
        leaves(got), leaves(want), fillvalue=(None, None)
    ):
        if got_path != want_path or type(got_leaf) is not type(want_leaf):
            return f"{got_path} = {got_leaf!r}, expected {want_path} = {want_leaf!r}"
        if isinstance(got_leaf, float):
            equal = math.isclose(
                got_leaf,
                want_leaf,
                rel_tol=FIXTURE_FLOAT_TOLERANCE,
                abs_tol=FIXTURE_FLOAT_TOLERANCE,
            )
        else:
            equal = got_leaf == want_leaf
        if not equal:
            return f"{got_path} = {got_leaf!r}, expected {want_leaf!r}"
    return None


def compare_camera_calib(calib1, calib2):
    assert calib1.get_label() == calib2.get_label()
    assert calib1.get_serial_number() == calib2.get_serial_number()
    assert np.allclose(
        calib1.get_transform_device_camera().to_matrix(),
        calib2.get_transform_device_camera().to_matrix(),
    )
    assert np.array_equal(calib1.get_image_size(), calib2.get_image_size())
    assert np.isclose(calib1.get_max_solid_angle(), calib2.get_max_solid_angle())

    if (calib1.get_valid_radius() is None) != (calib2.get_valid_radius() is None):
        raise AssertionError(
            "calib1.get_valid_radius() is {} != calib2.get_valid_radius() is {}",
            calib1.get_valid_radius(),
            calib2.get_valid_radius(),
        )
    if calib1.get_valid_radius() is not None:
        assert np.isclose(calib1.get_valid_radius(), calib2.get_valid_radius())

    assert np.isclose(
        calib1.get_time_offset_sec_device_camera(),
        calib2.get_time_offset_sec_device_camera(),
    )

    if (calib1.get_readout_time_sec() is None) != (
        calib2.get_readout_time_sec() is None
    ):
        raise AssertionError(
            "calib1.get_readout_time_sec() is {} != calib2.get_readout_time_sec() is {}",
            calib1.get_readout_time_sec(),
            calib2.get_readout_time_sec(),
        )
    if calib1.get_readout_time_sec() is not None:
        assert np.isclose(calib1.get_readout_time_sec(), calib2.get_readout_time_sec())

    assert calib1.get_model_name() == calib2.get_model_name()
    assert np.allclose(calib1.get_projection_params(), calib2.get_projection_params())


def compare_linear_rectification_model(model1, model2):
    assert np.allclose(model1.get_rectification(), model2.get_rectification())
    assert np.allclose(model1.get_bias(), model2.get_bias())


def compare_imu_calib(calib1, caib2):
    assert calib1.get_label() == caib2.get_label()
    assert np.allclose(
        calib1.get_transform_device_imu().to_matrix(),
        caib2.get_transform_device_imu().to_matrix(),
    )
    compare_linear_rectification_model(
        calib1.get_accel_model(), caib2.get_accel_model()
    )
    compare_linear_rectification_model(calib1.get_gyro_model(), caib2.get_gyro_model())


def compare_mag_calib(calib1, calib2):
    assert calib1.get_label() == calib2.get_label()
    compare_linear_rectification_model(calib1.get_model(), calib2.get_model())


def compare_baro_calib(calib1, calib2):
    assert calib1.get_label() == calib2.get_label()
    assert np.isclose(calib1.get_slope(), calib2.get_slope())
    assert np.isclose(calib1.get_offset_pa(), calib2.get_offset_pa())


def compare_microphone_calib(calib1, calib2):
    assert calib1.get_label() == calib2.get_label()
    assert np.isclose(
        calib1.get_d_sensitivity_1k_dbv(), calib2.get_d_sensitivity_1k_dbv()
    )


def compare_sensor_calib(calib1, calib2):
    assert calib1.sensor_calibration_type() == calib2.sensor_calibration_type()
    if (
        calib1.sensor_calibration_type()
        == calibration.SensorCalibrationType.CAMERA_CALIBRATION
    ):
        compare_camera_calib(calib1.camera_calibration(), calib2.camera_calibration())
    elif (
        calib1.sensor_calibration_type()
        == calibration.SensorCalibrationType.IMU_CALIBRATION
    ):
        compare_imu_calib(calib1.imu_calibration(), calib2.imu_calibration())
    elif (
        calib1.sensor_calibration_type()
        == calibration.SensorCalibrationType.MAGNETOMETER_CALIBRATION
    ):
        compare_mag_calib(
            calib1.magnetometer_calibration(), calib2.magnetometer_calibration()
        )
    elif (
        calib1.sensor_calibration_type()
        == calibration.SensorCalibrationType.BAROMETER_CALIBRATION
    ):
        compare_baro_calib(
            calib1.barometer_calibration(), calib2.barometer_calibration()
        )
    elif (
        calib1.sensor_calibration_type()
        == calibration.SensorCalibrationType.MICROPHONE_CALIBRATION
    ):
        compare_microphone_calib(
            calib1.microphone_calibration(), calib2.microphone_calibration()
        )
    else:
        raise ValueError(
            f"Unsupported sensor calibration type: {calib1.sensor_calibration_type()}"
        )


class PickleTests(unittest.TestCase):
    def test_device_version(self) -> None:
        for device_version in [
            calibration.DeviceVersion.Gen1,
            calibration.DeviceVersion.Gen2,
            calibration.DeviceVersion.NotValid,
        ]:
            pickled = pickle.dumps(device_version)
            unpickled = pickle.loads(pickled)
            assert unpickled == device_version

    def test_camera_calibration(self) -> None:
        for vrs_filepath in vrs_filepath_list:
            provider = data_provider.create_vrs_data_provider(vrs_filepath)
            calib = provider.get_device_calibration()
            for cam_label in calib.get_camera_labels():
                cam_calib = calib.get_camera_calib(cam_label)
                pickled = pickle.dumps(cam_calib)
                unpickled = pickle.loads(pickled)
                compare_camera_calib(cam_calib, unpickled)

    def test_imu_calibration(self) -> None:
        for vrs_filepath in vrs_filepath_list:
            provider = data_provider.create_vrs_data_provider(vrs_filepath)
            calib = provider.get_device_calibration()
            for imu_label in calib.get_imu_labels():
                imu_calib = calib.get_imu_calib(imu_label)
                pickled = pickle.dumps(imu_calib)
                unpickled = pickle.loads(pickled)
                compare_imu_calib(imu_calib, unpickled)

    def test_mag_calibration(self) -> None:
        for vrs_filepath in vrs_filepath_list:
            provider = data_provider.create_vrs_data_provider(vrs_filepath)
            calib = provider.get_device_calibration()
            for mag_label in calib.get_magnetometer_labels():
                mag_calib = calib.get_magnetometer_calib(mag_label)
                pickled = pickle.dumps(mag_calib)
                unpickled = pickle.loads(pickled)
                compare_mag_calib(mag_calib, unpickled)

    def test_baro_calibration(self) -> None:
        for vrs_filepath in vrs_filepath_list:
            provider = data_provider.create_vrs_data_provider(vrs_filepath)
            calib = provider.get_device_calibration()
            for baro_label in calib.get_barometer_labels():
                baro_calib = calib.get_barometer_calib(baro_label)
                pickled = pickle.dumps(baro_calib)
                unpickled = pickle.loads(pickled)
                compare_baro_calib(baro_calib, unpickled)

    def test_microphone_calibration(self) -> None:
        for vrs_filepath in vrs_filepath_list:
            provider = data_provider.create_vrs_data_provider(vrs_filepath)
            calib = provider.get_device_calibration()
            for mic_label in calib.get_audio_labels():
                mic_calib = calib.get_microphone_calib(mic_label)
                pickled = pickle.dumps(mic_calib)
                unpickled = pickle.loads(pickled)
                compare_microphone_calib(mic_calib, unpickled)

    def test_sensor_calibration(self) -> None:
        for vrs_filepath in vrs_filepath_list:
            provider = data_provider.create_vrs_data_provider(vrs_filepath)
            calib = provider.get_device_calibration()
            for label in calib.get_all_labels():
                sensor_calib = calib.get_sensor_calib(label)
                if sensor_calib is None:
                    continue
                pickled = pickle.dumps(sensor_calib)
                unpickled = pickle.loads(pickled)
                compare_sensor_calib(sensor_calib, unpickled)

    def test_device_calibration(self) -> None:
        for vrs_filepath in vrs_filepath_list:
            provider = data_provider.create_vrs_data_provider(vrs_filepath)
            calib = provider.get_device_calibration()
            pickled = pickle.dumps(calib)
            unpicked = pickle.loads(pickled)
            # compare device info
            assert calib.get_device_version() == unpicked.get_device_version()
            assert calib.get_device_subtype() == unpicked.get_device_subtype()
            assert calib.get_origin_label() == unpicked.get_origin_label()
            for label in calib.get_all_labels():
                # compare CAD extrinsics
                cad_extrinsics = calib.get_transform_device_sensor(label, True)
                if cad_extrinsics is None:
                    continue
                cad_extrinsics_unpicked = unpicked.get_transform_device_sensor(
                    label, True
                )
                assert np.allclose(
                    cad_extrinsics.to_matrix(), cad_extrinsics_unpicked.to_matrix()
                )

                # compare factory calbration
                sensor_calib = calib.get_sensor_calib(label)
                sensor_calib_unpickled = calib.get_sensor_calib(label)
                if sensor_calib is None:
                    continue
                compare_sensor_calib(sensor_calib, sensor_calib_unpickled)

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

        unpickled = pickle.loads(pickle.dumps(calib))

        assert unpickled.get_device_version_name() == "CustomCameraRig"
        assert calibration.device_calibration_to_json_string(
            unpickled
        ) == calibration.device_calibration_to_json_string(calib)

    def test_device_calibration_reads_nine_field_pickle(self) -> None:
        for vrs_filepath, (pickle_filepath, sha256) in zip(
            vrs_filepath_list, nine_field_pickles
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
                json.loads(calibration.device_calibration_to_json_string(calib)),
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

    def test_device_calibration_without_additions_writes_nine_field_pickle(
        self,
    ) -> None:
        # Releases with the 9-field state load the pickles in `nine_field_pickles`.
        # A calibration with no user CPF and no device class beyond its device version must
        # write the same state, field for field, so that they load its pickle too.
        # Fields that are floats need only agree to `FIXTURE_FLOAT_TOLERANCE`.
        for vrs_filepath, (pickle_filepath, sha256) in zip(
            vrs_filepath_list, nine_field_pickles
        ):
            nine_field_pickle = read_verified_fixture(pickle_filepath, sha256)
            from_vrs = data_provider.create_vrs_data_provider(
                vrs_filepath
            ).get_device_calibration()
            from_pickle = pickle.loads(nine_field_pickle)
            assert from_vrs.get_device_version_name() != ""
            assert from_pickle.get_device_version_name() == ""
            nine_field_state = pickled_state(nine_field_pickle)
            assert len(nine_field_state[1]) == 9

            for source, calib in (("VRS", from_vrs), ("fixture", from_pickle)):
                difference = first_difference(
                    pickled_state(pickle.dumps(calib)), nine_field_state
                )
                assert difference is None, (
                    f"{os.path.basename(vrs_filepath)} from {source}: {difference}"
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
        header = "label,trans_x,trans_y,trans_z,YAxis_x,YAxis_y,YAxis_z,ZAxis_x,ZAxis_y,ZAxis_z\n"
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


class CalibrationTests(unittest.TestCase):
    def _check_cam_rotation_by_pixel_unprojection(self, test_pixel, cam_calib) -> bool:
        """
        A helper function to check the rotation of camera calibration unprojects same pixels to same rays
        """
        # rotate camera
        cam_calib_cw90 = calibration.rotate_camera_calib_cw90deg(cam_calib)
        original_image_size = cam_calib.get_image_size()

        # Ray in device frame
        original_ray = (
            cam_calib.get_transform_device_camera()
            @ cam_calib.unproject_no_checks(test_pixel)
        )
        # Pixels are effectively rotated too!
        cw_90_ray = (
            cam_calib_cw90.get_transform_device_camera()
            @ cam_calib_cw90.unproject_no_checks(
                [original_image_size[1] - test_pixel[1] - 1, test_pixel[0]]
            )
        )

        # ray needs to be normalized for comparison
        original_ray /= original_ray[2]
        cw_90_ray /= cw_90_ray[2]

        return np.allclose(original_ray, cw_90_ray, rtol=1e-5)

    def test_fisheye_cubic_plus_rd4_projection(self) -> None:
        # [fu fv cu cv s k0..k5 p0..p12 s0 s1]
        params = np.array(
            [201.7, 201.6, 200.2, 199.9, -0.02]
            + [-0.1, 0.3, -0.6, 0.6, -0.35, 0.08]
            + [-5e-4, 5e-4, -8e-4, 8e-4, 4e-4, 4e-4, -1e-3]
            + [-7e-5, -2e-4, 2e-4, -4e-4, -2e-5, -4.6e-4]
            + [9e-4, -2.4e-4]
        )
        projection = calibration.CameraProjection(
            calibration.CameraModelType.FISHEYE_CUBIC_PLUS_RD4, params
        )
        self.assertEqual(
            projection.model_name(), calibration.CameraModelType.FISHEYE_CUBIC_PLUS_RD4
        )
        np.testing.assert_allclose(projection.get_focal_lengths(), [201.7, 201.6])
        np.testing.assert_allclose(projection.get_principal_point(), [200.2, 199.9])
        np.testing.assert_allclose(
            projection.project(np.array([0.0, 0.0, 1.0])), [200.2, 199.9]
        )

        ray = np.array([0.3, -0.2, 1.0])
        np.testing.assert_allclose(
            projection.unproject(projection.project(ray)), ray, atol=1e-6
        )

        unpickled = pickle.loads(
            pickle.dumps(calibration.CameraModelType.FISHEYE_CUBIC_PLUS_RD4)
        )
        self.assertEqual(unpickled, calibration.CameraModelType.FISHEYE_CUBIC_PLUS_RD4)

    def test_imu_calibration_getter(self) -> None:
        for vrs_filepath in vrs_filepath_list:
            provider = data_provider.create_vrs_data_provider(vrs_filepath)

            device_calib = provider.get_device_calibration()
            assert device_calib is not None

            imu_labels = ["imu-left", "imu-right"]

            raw_accel_data = np.array([1.0, 0.2, 3.1])
            raw_gyro_data = np.array([11.7, 1.2, 10.1])

            for label in imu_labels:
                imu_calib = device_calib.get_imu_calib(label)
                assert imu_calib is not None

                accel_model = imu_calib.get_accel_model()
                gyro_model = imu_calib.get_gyro_model()

                accel_rect = accel_model.get_rectification()
                accel_bias = accel_model.get_bias()

                gyro_rect = gyro_model.get_rectification()
                gyro_bias = gyro_model.get_bias()

                rectified_accel = imu_calib.raw_to_rectified_accel(raw_accel_data)
                rectified_accel_compare = np.linalg.inv(accel_rect) @ (
                    raw_accel_data - accel_bias
                )
                np.testing.assert_array_almost_equal(
                    rectified_accel, rectified_accel_compare
                )

                rectified_gyro = imu_calib.raw_to_rectified_gyro(raw_gyro_data)
                rectified_gyro_compare = np.linalg.inv(gyro_rect) @ (
                    raw_gyro_data - gyro_bias
                )
                np.testing.assert_array_almost_equal(
                    rectified_gyro, rectified_gyro_compare
                )

    def test_calibration_label(self) -> None:
        for vrs_filepath in vrs_filepath_list:
            provider = data_provider.create_vrs_data_provider(vrs_filepath)

            device_calib = provider.get_device_calibration()
            assert device_calib is not None

            sensor_labels = device_calib.get_all_labels()
            assert sensor_labels is not None
            origin_label = device_calib.get_origin_label()
            assert any(label == origin_label for label in sensor_labels)
            for label in sensor_labels:
                calib = device_calib.get_sensor_calib(label)
                assert calib is not None

                calib_type = calib.sensor_calibration_type()
                if calib_type == calibration.SensorCalibrationType.CAMERA_CALIBRATION:
                    assert calib.camera_calibration().get_label() == label
                elif calib_type == calibration.SensorCalibrationType.IMU_CALIBRATION:
                    assert calib.imu_calibration().get_label() == label
                elif (
                    calib_type
                    == calibration.SensorCalibrationType.MAGNETOMETER_CALIBRATION
                ):
                    assert calib.magnetometer_calibration().get_label() == label
                elif (
                    calib_type
                    == calibration.SensorCalibrationType.BAROMETER_CALIBRATION
                ):
                    assert calib.barometer_calibration().get_label() == label
                elif (
                    calib_type
                    == calibration.SensorCalibrationType.MICROPHONE_CALIBRATION
                ):
                    assert calib.microphone_calibration().get_label() == label
                elif (
                    calib_type == calibration.SensorCalibrationType.ARIA_ET_CALIBRATION
                ):
                    assert calib.aria_et_calibration().get_label() == label
                elif (
                    calib_type == calibration.SensorCalibrationType.ARIA_MIC_CALIBRATION
                ):
                    assert calib.aria_mic_calibration().get_label() == label

    def test_transform_cpf_sensor_flags_are_independent(self) -> None:
        for vrs_filepath in vrs_filepath_list:
            provider = data_provider.create_vrs_data_provider(vrs_filepath)
            device_calib = provider.get_device_calibration()
            assert device_calib is not None

            is_gen2 = (
                device_calib.get_device_version() == calibration.DeviceVersion.Gen2
            )

            generation_default = (
                calibration.CpfType.SvdBased
                if is_gen2
                else calibration.CpfType.CadBased
            )

            for label in device_calib.get_camera_labels():
                # Default resolves per generation.
                default = device_calib.get_transform_cpf_sensor(label)
                resolved = device_calib.get_transform_cpf_sensor(
                    label, False, generation_default
                )
                assert np.allclose(default.to_matrix(), resolved.to_matrix())

                # The two frames must actually differ.
                cad_cpf = device_calib.get_transform_cpf_sensor(
                    label, False, calibration.CpfType.CadBased
                )
                svd_cpf = device_calib.get_transform_cpf_sensor(
                    label, False, calibration.CpfType.SvdBased
                )
                assert not np.allclose(cad_cpf.to_matrix(), svd_cpf.to_matrix())

                # On the CAD path Default stays on CAD rather than following the generation.
                assert np.allclose(
                    device_calib.get_transform_cpf_sensor(
                        label, True, calibration.CpfType.Default
                    ).to_matrix(),
                    device_calib.get_transform_cpf_sensor(
                        label, True, calibration.CpfType.CadBased
                    ).to_matrix(),
                )

                # The two accessors compose back to T_Device_Sensor.
                for get_cad_value, cpf_type in [
                    (False, calibration.CpfType.CadBased),
                    (False, calibration.CpfType.SvdBased),
                    (True, calibration.CpfType.CadBased),
                ]:
                    composed = device_calib.get_transform_device_cpf(
                        cpf_type
                    ) @ device_calib.get_transform_cpf_sensor(
                        label, get_cad_value, cpf_type
                    )
                    assert np.allclose(
                        composed.to_matrix(),
                        device_calib.get_transform_device_sensor(
                            label, get_cad_value
                        ).to_matrix(),
                    )

                # get_cad_value=True with SvdBased is rejected.
                with self.assertRaisesRegex(
                    ValueError, "name no single device estimate"
                ):
                    device_calib.get_transform_cpf_sensor(
                        label, True, calibration.CpfType.SvdBased
                    )

    def test_random_accessor_index(self) -> None:
        for vrs_filepath in vrs_filepath_list:
            provider = data_provider.create_vrs_data_provider(vrs_filepath)

            streams = provider.get_all_streams()
            # Skip a few streams for Gen2, because the unit test sequence is known not to contain any data for certain streams
            streams_to_skip = [
                StreamId("281-1"),  # GPS
                StreamId("282-1"),  # Wifi
                StreamId("283-1"),  # Bluetooth
                StreamId("246-1"),  # Temperature
            ]
            for stream_id in streams:
                if (
                    vrs_filepath == vrs_filepath_list[1]
                    and stream_id in streams_to_skip
                ):
                    continue

                num_data = provider.get_num_data(stream_id)
                assert num_data > 0
                for i in range(0, num_data):
                    data = provider.get_sensor_data_by_index(stream_id, i)
                    assert data.sensor_data_type() != SensorDataType.NOT_VALID
                    assert data.stream_id() == stream_id

    def test_random_accessor_timestamp(self) -> None:
        for vrs_filepath in vrs_filepath_list:
            provider = data_provider.create_vrs_data_provider(vrs_filepath)

            streams = provider.get_all_streams()
            for stream_id in streams:
                for time_domain in (
                    TimeDomain.RECORD_TIME,
                    TimeDomain.DEVICE_TIME,
                    TimeDomain.HOST_TIME,
                ):
                    if not provider.supports_time_domain(stream_id, time_domain):
                        continue
                    first_time_ns = provider.get_first_time_ns(stream_id, time_domain)
                    last_time_ns = provider.get_last_time_ns(stream_id, time_domain)
                    assert first_time_ns <= last_time_ns
                    for time_ns in range(first_time_ns, last_time_ns, int(1e8)):
                        time_before_ns = provider.get_sensor_data_by_time_ns(
                            stream_id, time_ns, time_domain, TimeQueryOptions.BEFORE
                        ).get_time_ns(time_domain)
                        time_closest_ns = provider.get_sensor_data_by_time_ns(
                            stream_id, time_ns, time_domain, TimeQueryOptions.CLOSEST
                        ).get_time_ns(time_domain)
                        time_after_ns = provider.get_sensor_data_by_time_ns(
                            stream_id, time_ns, time_domain, TimeQueryOptions.AFTER
                        ).get_time_ns(time_domain)
                        assert time_before_ns <= time_ns
                        assert time_after_ns >= time_ns
                        delta = abs(time_closest_ns - time_ns)
                        assert delta <= (time_after_ns - time_ns) and delta <= (
                            time_ns - time_before_ns
                        )

    def test_random_accessor_timecode(self) -> None:
        provider = data_provider.create_vrs_data_provider(timecode_vrs_filepath)

        streams = provider.get_all_streams()
        for stream_id in streams:
            assert provider.supports_time_domain(stream_id, TimeDomain.TIME_CODE)

            first_time_ns = provider.get_first_time_ns(stream_id, TimeDomain.TIME_CODE)
            last_time_ns = provider.get_last_time_ns(stream_id, TimeDomain.TIME_CODE)
            first_device_time_ns = provider.convert_from_timecode_to_device_time_ns(
                first_time_ns
            )
            first_device_time_compare_ns = (
                provider.convert_from_synctime_to_device_time_ns(
                    first_time_ns, TimeSyncMode.TIME_CODE
                )
            )
            last_device_time_ns = provider.convert_from_timecode_to_device_time_ns(
                last_time_ns
            )
            last_device_time_compare_ns = (
                provider.convert_from_synctime_to_device_time_ns(
                    last_time_ns, TimeSyncMode.TIME_CODE
                )
            )
            assert first_device_time_ns == first_device_time_compare_ns
            assert last_device_time_ns == last_device_time_compare_ns

            assert first_time_ns <= last_time_ns
            assert first_device_time_ns <= last_device_time_ns
            for time_ns in range(first_time_ns, last_time_ns, int(1e7)):
                time_before_ns = provider.get_sensor_data_by_time_ns(
                    stream_id, time_ns, TimeDomain.TIME_CODE, TimeQueryOptions.BEFORE
                ).get_time_ns(TimeDomain.TIME_CODE)
                time_closest_ns = provider.get_sensor_data_by_time_ns(
                    stream_id, time_ns, TimeDomain.TIME_CODE, TimeQueryOptions.CLOSEST
                ).get_time_ns(TimeDomain.TIME_CODE)
                time_after_ns = provider.get_sensor_data_by_time_ns(
                    stream_id, time_ns, TimeDomain.TIME_CODE, TimeQueryOptions.AFTER
                ).get_time_ns(TimeDomain.TIME_CODE)
                assert time_before_ns <= time_ns
                assert time_after_ns >= time_ns
                delta = abs(time_closest_ns - time_ns)
                assert delta <= (time_after_ns - time_ns) and delta <= (
                    time_ns - time_before_ns
                )

    def test_camera_calibration_rotation(self) -> None:
        provider = data_provider.create_vrs_data_provider(timecode_vrs_filepath)
        sensor_name = "camera-rgb"
        # input: retrieve image calibration
        src_calib = provider.get_device_calibration().get_camera_calib(sensor_name)

        # 1. test for linear camera
        image_size = [300, 400]
        test_pixel = [10.4, 23.1]
        linear_calib = calibration.get_linear_camera_calibration(
            image_size[0],
            image_size[1],
            150,
            sensor_name,
            src_calib.get_transform_device_camera(),
        )
        self.assertTrue(
            self._check_cam_rotation_by_pixel_unprojection(
                test_pixel=test_pixel, cam_calib=linear_calib
            )
        )

        # 2. Test for Fisheye624 camera
        self.assertTrue(
            self._check_cam_rotation_by_pixel_unprojection(
                test_pixel=test_pixel, cam_calib=src_calib
            )
        )

    def test_rescale_camera_calibration(self) -> None:
        src_calib = calibration.get_linear_camera_calibration(
            2880, 2880, 1000, "camera-rgb"
        )

        rescaled_calib = calibration.rescale_camera_calibration(
            src_calib, (1408, 1408), calibration.DeviceVersion.Gen1
        )

        expected_calib = src_calib.rescale((1408, 1408), 0.5, np.array([32, 32]))
        compare_camera_calib(rescaled_calib, expected_calib)

    def test_rescale_camera_calibration_rejects_unsupported_transform(self) -> None:
        src_calib = calibration.get_linear_camera_calibration(
            2880, 2880, 1000, "camera-rgb"
        )

        with self.assertRaisesRegex(RuntimeError, "Unsupported camera rescale input"):
            calibration.rescale_camera_calibration(
                src_calib, (1000, 1000), calibration.DeviceVersion.Gen1
            )

    def test_rescale_camera_calibration_with_canonical_label(self) -> None:
        src_calib = calibration.get_linear_camera_calibration(
            2880, 2880, 1000, "custom-rgb"
        )

        rescaled_calib = calibration.rescale_camera_calibration(
            src_calib,
            (1408, 1408),
            calibration.DeviceVersion.Gen1,
            "camera-rgb",
        )

        expected_calib = src_calib.rescale((1408, 1408), 0.5, np.array([32, 32]))
        compare_camera_calib(rescaled_calib, expected_calib)

    def test_vrs_file_tags(self) -> None:
        provider = data_provider.create_vrs_data_provider(vrs_filepath_list[0])
        file_tags = provider.get_file_tags()
        assert len(file_tags) == 25


class DataProviderTests(unittest.TestCase):
    def test_vrs_file_metadata_gen1(self) -> None:
        provider = data_provider.create_vrs_data_provider(vrs_filepath_list[0])
        file_metadata = provider.get_metadata()
        assert file_metadata.device_serial == "1WM093701M1276"
        assert file_metadata.recording_profile == "profile9"
        assert file_metadata.shared_session_id == ""
        assert file_metadata.filename == "d3c61c3a-18ec-460e-a35c-cec9579494ca.vrs"
        assert (
            file_metadata.time_sync_mode
            == data_provider.MetadataTimeSyncMode.NotEnabled
        )
        assert (
            provider.get_time_sync_mode()
            == data_provider.MetadataTimeSyncMode.NotEnabled
        )
        assert file_metadata.device_id == "35ec1d5b-689d-4531-a0c9-1c8ff42d2e89"
        assert file_metadata.start_time_epoch_sec == 1649265055

    def test_vrs_file_metadata_gen2(self) -> None:
        provider = data_provider.create_vrs_data_provider(vrs_filepath_list[1])
        file_metadata = provider.get_metadata()
        assert file_metadata.device_serial == "1M0YCB3G7Y0055"
        assert file_metadata.recording_profile == "profile4"
        assert file_metadata.shared_session_id == ""
        assert file_metadata.filename == ""
        # The fixture carries a UTC time-sync stream (285-1, config mode "APP").
        # This used to read NotEnabled only because the Gen2 metadata filler
        # hardcoded it; the mode is now derived from the streams the file has.
        assert file_metadata.time_sync_mode == data_provider.MetadataTimeSyncMode.Utc
        assert provider.get_time_sync_mode() == data_provider.MetadataTimeSyncMode.Utc
        assert file_metadata.device_id == "f6e94724-e773-437e-a2fb-eb3e108bc54d"
        assert file_metadata.start_time_epoch_sec == 1749702390

    def test_metadata_time_sync_mode_values_are_bound(self) -> None:
        # SubGhz and Utc went unregistered for a while, so Python printed
        # MetadataTimeSyncMode.??? and comparing against them raised AttributeError.
        for name in (
            "NotEnabled",
            "Timecode",
            "Ntp",
            "TicSyncClient",
            "TicSyncServer",
            "SubGhz",
            "Utc",
        ):
            assert hasattr(data_provider.MetadataTimeSyncMode, name), name

    def test_eye_gaze_configuration_gen2(self) -> None:
        provider = data_provider.create_vrs_data_provider(vrs_filepath_list[1])
        stream_id = provider.get_stream_id_from_label("eyegaze")
        config = provider.get_eye_gaze_configuration(stream_id)
        # The checked-in v1 fixture has no v2 fields; VRS returns defaults.
        assert config.user_calibration_params_json == ""
        assert config.field_provenance_single == 0
        assert config.field_provenance_combined == 0
        assert (
            config.get_single_field_provenance(SingleFieldId.GAZE_ORIGIN)
            == FieldProvenance.SUPPORTED
        )
        assert (
            config.get_combined_field_provenance(CombinedFieldId.SPATIAL_GAZE_POINT)
            == FieldProvenance.SUPPORTED
        )
        # Enum wire-format contract: numeric values are the on-disk bits packed
        # into field_provenance_single/combined; changing them silently corrupts
        # every real ML eye-tracking recording, so pin them here.
        assert FieldProvenance.SUPPORTED.value == 0
        assert FieldProvenance.CALCULATED.value == 1
        assert FieldProvenance.HARDCODED.value == 2
        assert FieldProvenance.NOT_PRODUCED.value == 3
        assert SingleFieldId.GAZE_ORIGIN.value == 0
        assert SingleFieldId.GAZE_DIRECTION.value == 1
        assert SingleFieldId.BLINK.value == 4
        assert CombinedFieldId.GAZE_ORIGIN_COMBINED.value == 0
        assert CombinedFieldId.SPATIAL_GAZE_POINT.value == 5

    def test_device_version_gen1(self) -> None:
        provider = data_provider.create_vrs_data_provider(vrs_filepath_list[0])
        device_version = provider.get_device_version()
        assert device_version == calibration.DeviceVersion.Gen1

    def test_device_version_gen2(self) -> None:
        provider = data_provider.create_vrs_data_provider(vrs_filepath_list[1])
        device_version = provider.get_device_version()
        assert device_version == calibration.DeviceVersion.Gen2

    def test_neural_band_batch_python_access(self) -> None:
        # Round-trip user-visible fields through pybind; decoding lives in C++.
        batch = NeuralBandBatch()
        batch.arrival_timestamp_ns = 2_000_000_000
        batch.batch_sequence_number = 42
        batch.emg_channel_count = 2
        batch.emg_bits_per_adc_reading = 16

        emg_sub0 = NeuralBandEmgSample()
        emg_sub0.wristband_timestamp_ns = 1_999_500_000
        emg_sub0.device_timestamp_ns = 2_014_770_000
        emg_sub0.channel_values = [0x0102, 0x0304]
        emg_sub1 = NeuralBandEmgSample()
        emg_sub1.wristband_timestamp_ns = 2_000_000_000
        # Left unset: the mapping is optional, and None has to survive the bind.
        emg_sub1.channel_values = [0x0506, 0x0708]
        batch.emg = [emg_sub0, emg_sub1]

        accel_sample = NeuralBandAccelSample()
        accel_sample.wristband_timestamp_ns = 2_000_000_000
        accel_sample.device_timestamp_ns = 2_015_270_000
        accel_sample.accel_msec2 = [1.0, -2.0, 3.0]
        batch.accel = [accel_sample]

        gyro_sample = NeuralBandGyroSample()
        gyro_sample.wristband_timestamp_ns = 2_000_000_000
        gyro_sample.device_timestamp_ns = 2_015_270_000
        gyro_sample.gyro_radsec = [0.1, -0.2, 0.3]
        batch.gyro = [gyro_sample]

        assert batch.arrival_timestamp_ns == 2_000_000_000
        assert batch.batch_sequence_number == 42
        assert batch.emg_channel_count == 2
        assert batch.emg_bits_per_adc_reading == 16

        assert len(batch.emg) == 2
        assert batch.emg[0].wristband_timestamp_ns == 1_999_500_000
        assert batch.emg[0].device_timestamp_ns == 2_014_770_000
        assert list(batch.emg[0].channel_values) == [0x0102, 0x0304]
        assert batch.emg[1].wristband_timestamp_ns == 2_000_000_000
        assert batch.emg[1].device_timestamp_ns is None
        assert list(batch.emg[1].channel_values) == [0x0506, 0x0708]

        assert len(batch.accel) == 1
        assert batch.accel[0].wristband_timestamp_ns == 2_000_000_000
        assert batch.accel[0].device_timestamp_ns == 2_015_270_000
        assert np.allclose(np.asarray(batch.accel[0].accel_msec2), [1.0, -2.0, 3.0])

        assert len(batch.gyro) == 1
        assert batch.gyro[0].wristband_timestamp_ns == 2_000_000_000
        assert batch.gyro[0].device_timestamp_ns == 2_015_270_000
        assert np.allclose(np.asarray(batch.gyro[0].gyro_radsec), [0.1, -0.2, 0.3])
