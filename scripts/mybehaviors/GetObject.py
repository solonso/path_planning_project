import rospy
import rospkg
from std_srvs.srv import Trigger, TriggerRequest
import py_trees


# Behavior for calling `get_object`
class GetObject(py_trees.behaviour.Behaviour):
    def __init__(self, name):
        super(GetObject, self).__init__(name)
        self.blackboard = self.attach_blackboard_client(name=self.name)
        self.blackboard.register_key("haveObj", access=py_trees.common.Access.WRITE)
        self.blackboard.haveObj =False

    def setup(self):
        self.logger.debug("  %s [GetObject::setup()]" % self.name)
        rospy.wait_for_service("/manage_objects/get_object")
        try:
            self.server = rospy.ServiceProxy("/manage_objects/get_object", Trigger)
            self.logger.debug("  %s [GetObject::setup() Server connected!]" % self.name)
        except rospy.ServiceException as e:
            self.logger.debug("  %s [GetObject::setup() ERROR!]" % self.name)

    def initialise(self):
        self.logger.debug("  %s [GetObject::initialise()]" % self.name)

    def update(self):
        try:
            self.logger.debug(
                "  {}: call service /manage_objects/get_object".format(self.name)
            )
            if not self.blackboard.haveObj:
                print("Not holding Obj..........!")
                resp = self.server(TriggerRequest())
                if resp.success:
                    self.blackboard.haveObj = True
                    return py_trees.common.Status.SUCCESS
            else:
                return py_trees.common.Status.FAILURE
        except:
            self.logger.debug(
                "  {}: Error calling service /manage_objects/get_object".format(
                    self.name
                )
            )
            return py_trees.common.Status.FAILURE

    def terminate(self, new_status):
        self.logger.debug(
            "  %s [GetObject::terminate().terminate()][%s->%s]"
            % (self.name, self.status, new_status)
        )
