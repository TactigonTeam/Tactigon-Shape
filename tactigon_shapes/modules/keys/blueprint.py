import tempfile
import zipfile
from pathlib import Path

from flask import Blueprint, current_app, flash, redirect, render_template, request, url_for

from tactigon_shapes.extensions.extension import get_interface
from tactigon_shapes.models import BASE_PATH
from tactigon_shapes.modules.keys import get_auth_state
from tactigon_shapes.modules.keys.extension import ShapeAuth
from tactigon_shapes.modules.keys.models import AuthConfig
from tactigon_shapes.utils.request_utils import stop_shape

bp = Blueprint("keys", __name__, url_prefix="/keys", template_folder="templates")

MAX_KEY_FILE_SIZE = 5 * 1024 * 1024


def _configured_key_files(config: AuthConfig) -> set[str]:
    key_files = {config.public_key_file, config.jwt_file}
    if len(key_files) != 2 or any(Path(filename).name != filename for filename in key_files):
        raise ValueError("The configured key filenames are invalid.")
    return key_files


def _install_key_pair(archive, config: AuthConfig, keys_path: Path) -> None:
    keys_path.mkdir(parents=True, exist_ok=True)
    key_files = _configured_key_files(config)

    with zipfile.ZipFile(archive) as zip_file:
        members = [member for member in zip_file.infolist() if not member.is_dir()]
        names = {member.filename for member in members}
        if names != key_files or len(members) != len(key_files):
            expected = ", ".join(sorted(key_files))
            raise ValueError(f"The ZIP must contain only {expected}.")

        for member in members:
            if Path(member.filename).name != member.filename:
                raise ValueError("The ZIP contains an invalid file path.")
            if member.file_size > MAX_KEY_FILE_SIZE:
                raise ValueError(f"{member.filename} is too large.")

        with tempfile.TemporaryDirectory(dir=keys_path) as temporary_path:
            temporary_dir = Path(temporary_path)
            for member in members:
                (temporary_dir / member.filename).write_bytes(zip_file.read(member))

            for filename in key_files:
                (temporary_dir / filename).replace(keys_path / filename)


@bp.route("/upload", methods=["POST"])
def upload_keys():
    archive = request.files.get("keys_zip")
    if archive is None or not archive.filename:
        flash("Select a ZIP file containing the Shape keys.", "warning")
        return redirect(url_for("keys.index"))

    try:
        auth = ShapeAuth()
        _install_key_pair(archive.stream, auth._config, auth.keys_path)

        auth.load()
        auth.update_extensions(current_app)
    except (OSError, ValueError, zipfile.BadZipFile, RuntimeError) as error:
        current_app.logger.warning("Unable to install Shape keys: %s", error)
        flash(str(error), "danger")
    else:
        if auth.error_message:
            flash(auth.error_message, "danger")
        else:
            flash("Shape keys loaded successfully.", "success")

    return redirect(url_for("keys.index"))


@bp.route("/delete", methods=["POST"])
def delete_keys():
    try:
        auth = ShapeAuth()
        config = auth._config or AuthConfig.default()
        for filename in _configured_key_files(config):
            key_path = auth.keys_path / filename
            if key_path.exists():
                key_path.unlink()

        auth.load()
        auth.update_extensions(current_app)
    except (OSError, RuntimeError, ValueError) as error:
        current_app.logger.warning("Unable to delete Shape keys: %s", error)
        flash(str(error), "danger")
    else:
        flash("Shape keys deleted. Upload a new ZIP to enable the modules.", "warning")

    return redirect(url_for("keys.index"))

@bp.route("/")
@stop_shape
def index():
    return render_template("keys/index.jinja", **get_auth_state())
