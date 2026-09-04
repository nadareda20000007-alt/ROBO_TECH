from zope.interface import Interface , implementer

class IDCMotor (Interface):
    """" """
    
    def drive():
        """" """
    def driveForward():
        """" """
    def driveBackward():
        """" """
    def stop():
        """" """
    def direction():
        """" """

@implementer(IDCMotor)
class thrust_drive:
    def __int__(self , speed ,direction):
        self.speed= speed
        self.direction = direction

    def driveForward(self , speed):
        """" moves forward"""
        self.speed=100
        self.direction= "forward"
    def driveBackward(self , speed):
        """" moves backward"""
        self.speed=-100
        self.direction= "backward"
    def stop(self):
        """" the ROVstops"""
        self.speed=0
        self.direction= "NONE"

    def direction (self , direction , speed):
        """the direction it moves in"""
        self.direction = direction

