"""Compile the actual template: lateral drag must act near COM, not midships."""
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET
import numpy as np
import pytest

PACKAGE=Path(__file__).resolve().parents[1]


def test_compiled_m10_preserves_a_hydrodynamic_frame_at_the_center_of_mass(tmp_path):
    xacro=pytest.importorskip('xacro')
    document=xacro.process_file(str(PACKAGE/'description/urdf/m10_no_battery.urdf.xacro'),
                                mappings={'namespace':'m10','name':'m10'})
    urdf=tmp_path/'m10.urdf';urdf.write_text(document.toxml())
    root=ET.fromstring(document.toxml())
    origin=root.find("joint[@name='m10/hydrodynamics_joint']/origin")
    cog=root.find("link[@name='m10/base_footprint']/inertial/origin")
    assert origin is not None and cog is not None
    assert np.allclose(np.fromstring(origin.get('xyz'),sep=' '),np.fromstring(cog.get('xyz'),sep=' '))
    result=subprocess.run(['gz','sdf','-p',str(urdf)],capture_output=True,text=True,check=True)
    sdf=ET.fromstring(result.stdout);model=sdf.find('model')
    assert model.find("link[@name='m10/hydrodynamics_link']") is not None, 'Fixed joint reduction discarded the force reference frame'
    plugin=model.find("plugin[@name='gz::sim::systems::Hydrodynamics']")
    assert plugin.findtext('link_name')=='m10/hydrodynamics_link'
