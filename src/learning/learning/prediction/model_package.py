# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Read and validate exported acceleration-model package metadata."""

from dataclasses import dataclass
import json
from pathlib import Path


EXPECTED_ACCELERATION_OUTPUT = ('u_dot', 'v_dot', 'r_dot')


@dataclass(frozen=True)
class AccelerationPackageMetadata:
    """Describe state, command, output, and runtime model semantics."""

    package_dir: Path
    model_id: str
    state_order: tuple
    control_order: tuple
    output_order: tuple
    requires_torch: bool
    data_coordinate_mapping: str
    files: dict

    @classmethod
    def load(cls, package_dir):
        """Load ``manifest.json`` and enforce the 3DOF output contract."""
        package_path = Path(package_dir)
        manifest_path = package_path / 'manifest.json'
        if not manifest_path.exists():
            raise FileNotFoundError(
                f'Missing model manifest: {manifest_path}'
            )
        with manifest_path.open('r', encoding='utf-8') as file:
            manifest = json.load(file)

        interface = manifest.get('interface', {})
        output_order = tuple(interface.get('output_order', ()))
        if output_order != EXPECTED_ACCELERATION_OUTPUT:
            raise ValueError(
                'model output_order must be '
                f'{EXPECTED_ACCELERATION_OUTPUT}, got {output_order}'
            )

        runtime = manifest.get('runtime', {})
        mapping = runtime.get('data_coordinate_mapping', {})
        if not isinstance(mapping, dict):
            mapping = {}

        return cls(
            package_dir=package_path,
            model_id=str(manifest.get('model_id', package_path.name)),
            state_order=tuple(interface.get('state_order', ())),
            control_order=tuple(interface.get('control_order', ())),
            output_order=output_order,
            requires_torch=bool(runtime.get('requires_torch', False)),
            data_coordinate_mapping=str(
                mapping.get('mapping_id', 'unspecified')
            ),
            files=dict(manifest.get('files', {})),
        )

    def file_path(self, key, default_name):
        """Resolve one file declared by the model package manifest."""
        filename = self.files.get(key, default_name)
        return self.package_dir / str(filename)
