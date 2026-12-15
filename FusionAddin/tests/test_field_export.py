
import os, sys, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "lib"))
from fusion.field_export import build_field_import, collect_field_export, extract_apriltag_id
class Occ:
    def __init__(self, name, visible=True, t=(0,0,0)):
        self.name=name; self.isLightBulbOn=visible; self.translation=t
class TestFieldExport(unittest.TestCase):
    def test_tag_names(self):
        self.assertEqual(extract_apriltag_id("AprilTag_7"), 7)
        self.assertEqual(extract_apriltag_id("Tag_12"), 12)
        self.assertIsNone(extract_apriltag_id("Hub"))
    def test_visible_only_no_single_root(self):
        occs=[Occ("Hub"),Occ("AprilTag_3",t=(1,2,0.3)),Occ("Hidden",False),Occ("Tag_9",False)]
        visible,tags=collect_field_export(occs)
        self.assertEqual(visible,["Hub","AprilTag_3"])
        self.assertEqual(tags[0]["ID"],3)
        self.assertEqual(tags[0]["pose"]["translation"]["x"],1)
    def test_build_field_import_bbox(self):
        hub=Occ("Hub"); hub.boundingBoxM={"min":[4,3,0],"max":[5,4,2]}
        data=build_field_import([hub,Occ("AprilTag_7",t=(1,2,0.3))],"Synthetic")
        self.assertEqual(data["occurrences"][0]["boundingBoxM"]["max"],[5,4,2])
        self.assertEqual(data["apriltags"][0]["ID"],7)
if __name__=="__main__":
    unittest.main()
