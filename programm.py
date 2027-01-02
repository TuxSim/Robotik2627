# Die Klassen (Baupläne) für den Roboter und den GPS-Sensor werden importiert, damit Roboter- und GPS-Objekte erstellt werden können.
from controller import Robot, Camera, GPS # pyright: ignore[reportMissingImports]
from collections import deque
import numpy as np
import math
import struct # Use the struct module in order to pack the message sent to the Main Supervisor
import cv2
import logging


debug = True

max_velocity = 6.28
drive_speed = max_velocity
snapToGrid= True
lopTriggered = False
batteryLevel = None
lastBatteryRequestTime = -float("inf")
batteryUpdated = False
roll = 0
pitch = 0
yaw = 0

currentRoom = 1

distanceTile=0.12
precisionMoving=0.005
precisionRotation= math.radians(0.5)

finalMap = []
map2x = [ 
    [-1, -1, -1,],
    [-1, -1, -1,],
    [-1, -1, -1,],
]

robot = Robot()
timestep = int(robot.getBasicTimeStep())
startZeit = robot.getTime()

receiver = robot.getDevice("receiver")
emitter = robot.getDevice("emitter")
receiver.enable(timestep)
wheel1 = robot.getDevice("wheel1 motor")
wheel2 = robot.getDevice("wheel2 motor")
wheel1.setPosition(float("inf"))
wheel2.setPosition(float("inf"))
rotationsSensorLinks = wheel1.getPositionSensor()
rotationsSensorRechts = wheel2.getPositionSensor()
rotationsSensorLinks.enable(timestep)
rotationsSensorRechts.enable(timestep)
lidar = robot.getDevice("lidar")
lidar.enable(timestep)
distanceSensor = robot.getDevice("distance sensor1")
distanceSensor.enable(timestep)
gps = robot.getDevice("gps")
colorSensor = robot.getDevice("colour_sensor")
inertialUnit = robot.getDevice("inertial_unit")
inertialUnit.enable(timestep)
gps.enable(timestep)
colorSensor.enable(timestep)
cam_c:Camera = robot.getDevice("camera2")
cam_r:Camera = robot.getDevice("camera3")
# cam_l:Camera = robot.getDevice("camera1")
cam_c.enable(timestep)
cam_r.enable(timestep)
# cam_l.enable(timestep)

def delayTicks(ticks):
    for i in range (ticks):
        robot.step(timestep)

def delay(time:int):
	initTime = robot.getTime()
	while robot.step(timestep) != -1:
		if (robot.getTime() - initTime) * 1000.0 > time:
			return None

class ColorFormatter(logging.Formatter):
    COLORS = {
        logging.DEBUG: "\033[36m",     # Cyan
        logging.INFO: "\033[32m",      # Grün
        logging.WARNING: "\033[33m",   # Gelb
        logging.ERROR: "\033[31m",     # Rot
        logging.CRITICAL: "\033[41m",  # Roter Hintergrund
    }
    RESET = "\033[0m"

    def format(self, record):
        message = super().format(record)
        color = self.COLORS.get(record.levelno, "")
        return f"{color}{message}{self.RESET}" if color else message


class UsSensorEvaluator:
    def checkHoleInFront():
        if 0.55<distanceSensor.getValue()<0.57:
            print("USHole")
            return True
        return False

class ColorSensor:

    def readColor():
        image = colorSensor.getImage()
        r = colorSensor.imageGetRed(image, 1, 0, 0)
        g = colorSensor.imageGetGreen(image, 1, 0, 0)
        b = colorSensor.imageGetBlue(image, 1, 0, 0)
        return [r, g, b]

    def getTileType():
        r, g, b = ColorSensor.readColor()
        print(f'rot: {r}, grün  {g}, blau {b}')
        if r < 31 and g < 31 and b < 31:
            logging.info("ColorHole")
            return "hole"
        elif r < 10 and 190 < g < 205 and 190 < b < 205:
            logging.info("Contact")
            return "Contact"
        elif 165 < r < 175 and 130 < g < 145 and 70 < b < 80:
            logging.info("Swamp")
            return "Swamp"
        elif 30 < r < 60 and 30 < g < 60 and 30 < b < 60 and abs(min(r,g,b)-max(r,g,b))<5: #rot: 75, grün  82, blau 100
            logging.info("Checkpoint")
            return "Checkpoint"
        elif 45 < r < 55 and 45 < g < 55 and 230 < b < 240:
            logging.info("blue")
            return "blue"
        elif 105 < r < 115 and 40 < g < 55 and 180 < b < 200:
            logging.info("purple")
            return "purple"
        elif 225 < r < 240 and 225 < g < 240 and 40 < b < 55:
            logging.info("yellow")
            return "yellow"
        elif 20 < r < 40 and 220 < g < 235 and 20 < b < 40:
            logging.info("green")
            return "green"
        elif 225 < r and 180 < g < 195 and 40 < b < 55:
            logging.info("orange")
            return "orange"
        elif 230 < r and 40 < g < 55 and 40 < b < 55:
            logging.info("red")
            return "red"
        return "unknown"

    def checkHole():
        if ColorSensor.getTileType()=="hole":
            return True
        return False

class LidarEvaluator:

    def checkRange(a, b, c, min_ac, max_ac, min_b, max_b, codes):
        if min_ac < lidar.getLayerRangeImage(0)[a] < max_ac and min_ac < lidar.getLayerRangeImage(0)[c] < max_ac:
            return codes[0]
        elif min_ac < lidar.getLayerRangeImage(0)[a] < max_ac:
            return codes[1]
        elif min_ac < lidar.getLayerRangeImage(0)[c] < max_ac:
            return codes[2]
        elif min_b < lidar.getLayerRangeImage(0)[b] < max_b:
            return codes[3]
        return 0

    def checkShortwall(a, b, c):
        return LidarEvaluator.checkRange(a, b, c, 0.0, 0.075, 0.0, 0.072, (1, 2, 3, 7))
    
    def checkWall(a, b, c):
        return LidarEvaluator.checkRange(a, b, c, 0.0, 0.075, 0.0, 0.072, (1, 2, 3, 7))

    def checkMidWall(a, b, c):
        return LidarEvaluator.checkRange(a, b, c, 0.075, 0.138, 0.072, 0.132, (10, 11, 12, 13))

    def checkFarWall(a, b, c):
        distances = []

        for offset in range(-10, 11, 2):
            d = lidar.getLayerRangeImage(0)[(b + offset) % 512]

            if math.isfinite(d) and 0.138 < d < 0.198:
                distances.append(d)

        if len(distances) < 3:
            return 0

        if max(distances) - min(distances) > 0.015:
            return 0

        return 14

    def checkFrontWall():
        return LidarEvaluator.checkWall(108, 128, 148)

    def checkRightWall():
        return LidarEvaluator.checkWall(236, 256, 276)

    def checkBackWall():
        return LidarEvaluator.checkWall(364, 384, 404)

    def checkLeftWall():
        return LidarEvaluator.checkWall(492, 0, 20)

    def checkMidFrontWall():
        return LidarEvaluator.checkMidWall(108, 128, 148)

    def checkMidRightWall():
        return LidarEvaluator.checkMidWall(236, 256, 276)

    def checkMidBackWall():
        return LidarEvaluator.checkMidWall(364, 384, 404)

    def checkMidLeftWall():
        return LidarEvaluator.checkMidWall(492, 0, 20)

    def checkFarFrontWall():
        return LidarEvaluator.checkFarWall(108, 128, 148)

    def checkFarRightWall():
        return LidarEvaluator.checkFarWall(236, 256, 276)

    def checkFarBackWall():
        return LidarEvaluator.checkFarWall(364, 384, 404)

    def checkFarLeftWall():
        return LidarEvaluator.checkFarWall(492, 0, 20)

    def checkRoundedCorner(corner):
        center = {"front_right": 192, "back_right": 320, "back_left": 448, "front_left": 64}[corner]
        center_d, edge_l, edge_r = [], [], []

        for off in range(-22, 23):
            d = lidar.getLayerRangeImage(0)[(center + off) % 512]

            if 0.015 < d < 0.14:
                if abs(off) <= 4:
                    center_d.append(d)
                elif -22 <= off <= -14:
                    edge_l.append(d)
                elif 14 <= off <= 22:
                    edge_r.append(d)

        if min(len(center_d), len(edge_l), len(edge_r)) < 3:
            return 0

        avg_center = sum(center_d) / len(center_d)
        avg_l = sum(edge_l) / len(edge_l)
        avg_r = sum(edge_r) / len(edge_r)
        avg_edge = (avg_l + avg_r) / 2

        if avg_center < 0.072 and avg_center < avg_edge * 0.95 and abs(avg_l - avg_r) / avg_edge < 0.25:
            return 2
        return 0


class EmitterCommunicator:

    def signalEoP():
        MotionController.stop()
        robot.step(timestep)
        emitter.send(struct.pack("c", b"E"))
        robot.step(timestep)

    def signalLoP():
        emitter.send(struct.pack("c", b"L"))

    def requestGameInformation():
        emitter.send(struct.pack("c", b"G"))

    def sendMap():
        MotionController.stop()
        robot.step(timestep)
        final_np = np.array(finalMap, dtype=str)
        s_bytes = struct.pack("2i", *final_np.shape)
        flatMap = ",".join(final_np.flatten())
        emitter.send(s_bytes + flatMap.encode("utf-8"))
        robot.step(timestep)
        emitter.send(struct.pack("c", b"M"))
        robot.step(timestep)
        EmitterCommunicator.signalEoP()

    def sendPos(victimType: str):
        if victimType.isspace():
            print("Fehler: Kein VictimType angegeben, abbrechen")
            return
        print("Position für " + victimType + " wird gesendet")
        delay(1500)
        emitter.send(struct.pack("i i c", int(gps.getValues()[0] * 100), int(gps.getValues()[2] * 100), bytes(victimType, "utf-8")))
        delay(1500)

class ReceiverCommunicator:

    def checkInput() -> bool:
        return receiver.getQueueLength() > 0

    def processIncomingPackets():
        global lopTriggered, batteryLevel, batteryUpdated

        while ReceiverCommunicator.checkInput():
            receivedData = receiver.getBytes()

            if len(receivedData) == 20:
                header, _, _, _, bat = struct.unpack('c f i i f', receivedData)
                if header.decode("utf-8") == 'G':
                    batteryLevel = bat
                    batteryUpdated = True

            elif len(receivedData) == 1 and struct.unpack('c', receivedData)[0].decode("utf-8") == 'L':
                if not lopTriggered:
                    print("Detected Lack of Progress!")
                lopTriggered = True

            receiver.nextPacket()

    def checkLoP() -> bool:
        ReceiverCommunicator.processIncomingPackets()
        return lopTriggered

    def checkBattery():
        global lastBatteryRequestTime, batteryUpdated

        if robot.getTime() - lastBatteryRequestTime >= 1.0:
            emitter.send(struct.pack('c', b'G'))
            lastBatteryRequestTime = robot.getTime()

        ReceiverCommunicator.processIncomingPackets()

        if batteryUpdated:
            batteryUpdated = False
            return batteryLevel
        return None

    def checkGameInformation(): # FEHLER: Wenn ein Paket da ist, aber nicht 'G' ist, gibt die Funktion None zurück.
                                # Im 'G'-Fall fehlt return True. Außerdem wird nextPacket() nur im 'G'-Fall aufgerufen,
                                # sodass andere Pakete den Puffer blockieren.
                                # Vorschlag: nextPacket() immer aufrufen und explizit True/False zurückgeben.
        if ReceiverCommunicator.checkInput():
            receivedData = receiver.getBytes()
            tup = struct.unpack('c f i', receivedData) # Parse data into char, float, int
            if tup[0].decode("utf-8") == 'G':
                print(f'Game Score: {tup[1]}  Remaining time: {tup[2]}')
                receiver.nextPacket() # Discard the current data packet
        pass

class MotionController:
    def moveStep():
        global yaw
        global lopTriggered
        x = gps.getValues()[0]
        z = gps.getValues()[2]
        _, _, yaw = inertialUnit.getRollPitchYaw()
        rotation = (round(math.degrees(yaw) / 90) * 90) % 360
        tileX, tileZ = MotionController.getTile(x, z)
        if rotation == 0:
            goalX, goalZ = tileX, tileZ - distanceTile
        elif rotation == 90:
            goalX, goalZ = tileX - distanceTile, tileZ
        elif rotation == 180:
            goalX, goalZ = tileX, tileZ + distanceTile
        else:
            goalX, goalZ = tileX + distanceTile, tileZ
        startX, startZ = x, z
        distanceLeft = math.sqrt((goalX - x)**2 + (goalZ - z)**2)
        while distanceLeft > precisionMoving:
            lopTriggered = ReceiverCommunicator.checkLoP()
            if lopTriggered or room_tracker.room == 4:
                break
            x = gps.getValues()[0]
            z = gps.getValues()[2]
            if ((x - startX) * (goalX - startX) + (z - startZ) * (goalZ - startZ) >= (goalX - startX)**2 + (goalZ - startZ)**2):
                break
            distanceLeft = math.sqrt((goalX - x)**2 + (goalZ - z)**2)
            moveDoneProzent = (1 - distanceLeft / distanceTile)**25
            moveSpeed = min(6.28, 6.28 - 6.03 * (3 * moveDoneProzent**2 - 2 * moveDoneProzent**3))
            MotionController.forward(moveSpeed)
            if robot.step(timestep) == -1:
                break
        MotionController.stop()
        MapingFullWalls2x.updateMap()
        if MovementEvaluator.checkWall("front") == 0:
            MovementEvaluator.updateFrontTile()

    def getTile(x, z):
        tileX = originPosX + round((x - originPosX) / distanceTile) * distanceTile
        tileZ = originPosZ + round((z - originPosZ) / distanceTile) * distanceTile
        return [tileX, tileZ]

    def get2xMapCoordinates(x, z):
        return [round((x - originPosX) / distanceTile) * 2 + 1,
                round((z - originPosZ) / distanceTile) * 2 + 1]

    def get1xMapCoordinates(x, z):
        return [round((x - originPosX) / distanceTile),
                round((z - originPosZ) / distanceTile)]

    def setDegreeRotation(degree):
        global yaw
        target = math.radians(degree)
        _, _, yaw = inertialUnit.getRollPitchYaw()
        error = (yaw - target + math.pi) % (2 * math.pi) - math.pi

        while abs(error) > precisionRotation / 2:
            turnDoneProzent = (1 - abs(error) / (2 * math.pi))**25
            turnSpeed = 6.28 - 6.03 * (3 * turnDoneProzent**2 - 2 * turnDoneProzent**3)
            if error > 0:
                MotionController.turnRight(turnSpeed)
            else:
                MotionController.turnLeft(turnSpeed)
            if robot.step(timestep) == -1:
                break
            _, _, yaw = inertialUnit.getRollPitchYaw()
            error = (yaw - target + math.pi) % (2 * math.pi) - math.pi

        MotionController.stop()
        MapingFullWalls2x.updateMap()
        if MovementEvaluator.checkWall("front") == 0:
            MovementEvaluator.updateFrontTile()

    def forward(speed=drive_speed):
        wheel1.setVelocity(speed); wheel2.setVelocity(speed)

    def backward(speed=drive_speed):
        wheel1.setVelocity(-speed); wheel2.setVelocity(-speed)

    def turnRight(speed=drive_speed):
        wheel1.setVelocity(-speed); wheel2.setVelocity(speed)

    def turnLeft(speed=drive_speed):
        wheel1.setVelocity(speed); wheel2.setVelocity(-speed)

    def stop():
        wheel1.setVelocity(0); wheel2.setVelocity(0)

    def ninetyDegreeRotation(direction):
        global yaw
        _, _, yaw = inertialUnit.getRollPitchYaw()
        startRotation = round(math.degrees(yaw) / 90) * 90 if snapToGrid else math.degrees(yaw)
        if direction == "right":
            MotionController.setDegreeRotation(startRotation - 90)
        elif direction == "left":
            MotionController.setDegreeRotation(startRotation + 90)


class MovementEvaluator:

    def checkWall(direction):
        return MapingFullWalls2x.checkWall(direction)

    def updateFrontTile():
        tileType = ColorSensor.getTileType()
        if ColorSensor.checkHole() or UsSensorEvaluator.checkHoleInFront():
            MappingTiles1x.updateFrontTile("hole")
        elif tileType == "Contact":
            MappingTiles1x.updateFrontTile("Contact")
        elif tileType == "Swamp":
            MappingTiles1x.updateFrontTile("Swamp")
        elif tileType == "Checkpoint":
            MappingTiles1x.updateFrontTile("Checkpoint")
        #Transition tiles
        elif tileType == "blue":
            MappingTiles1x.updateFrontTile("blue")
        elif tileType == "purple":
            MappingTiles1x.updateFrontTile("purple")
        elif tileType == "yellow":
            MappingTiles1x.updateFrontTile("yellow")
        elif tileType == "green":
            MappingTiles1x.updateFrontTile("green")
        elif tileType == "orange":
            MappingTiles1x.updateFrontTile("orange")
        elif tileType == "red":
            MappingTiles1x.updateFrontTile("red")

class CamEvaluator:

    def check(self) -> str:
        bild:list = []
        # img_l:np.ndarray = np.frombuffer(cam_l.getImage(), np.uint8).reshape((cam_l.getHeight(), cam_l.getWidth(), 4))
        img_c:np.ndarray = np.frombuffer(cam_c.getImage(), np.uint8).reshape((cam_c.getHeight(), cam_c.getWidth(), 4))
        img_r:np.ndarray = np.frombuffer(cam_r.getImage(), np.uint8).reshape((cam_r.getHeight(), cam_r.getWidth(), 4))

        bildL:list[int] = []
        bildC:list[int] = []
        bildR:list[int] = []

        #print( "Links:" + str(erkennen.ecke()[1]))
        #print("Rechts:" + str(erkennen.ecke()[0]))
        # zonen.ecke kleiner halb Feld (2) oder kleiner ein Feld (1,2)
        if LidarEvaluator.checkFrontWall() :             #usVorneRechts_0.getValue() < 0.2: # or True:
            if debug: print("Überprüfe Vorne")
            bildR:list[int] = self.checkImg(img_c)  #FEHLER sollte eigentlich bildC sein weil wir checken ja auch img_c und nicht bildR
        if LidarEvaluator.checkLeftWall():             #usHalbVorneLinks_6.getValue() < 0.7:
            if debug: print("Überprüfe Links")
            # bildL:list[int] = self.checkImg(img_l)
        if LidarEvaluator.checkRightWall():             #usHalbVorneRechts_1.getValue() < 0.7 and usVorneRechts_0.getValue() < 0.2:
            if debug: print("Überprüfe Rechts")
            bildR:list[int] = self.checkImg(img_r)

        waende:list = [2,2,2]#erkennen.ecke()  # [rechts, links, vorne]
        print(f'Bildlängen: C:{len(bildC)}, L:{len(bildL)}, R:{len(bildR)}')
        if len(bildC) > 5 and waende[2] == 2 :       # != 9
            bild = ["c", str(bildC[0]), str(bildC[1]), str(bildC[2]), str(bildC[3]), str(bildC[4]), str(bildC[5])]
        if len(bildL) > 5 and waende[1] == 2 :
            bild = ["l", str(bildL[0]), str(bildL[1]), str(bildL[2]), str(bildL[3]), str(bildL[4]), str(bildL[5])]
        if len(bildR) > 5 and waende[0] == 2 :
            bild = ["r", str(bildR[0]), str(bildR[1]), str(bildR[2]), str(bildR[3]), str(bildR[4]), str(bildR[5])]

        if len(bild) > 0:
            print("Bild auf Kamera " + str(bild[0]) + ": " + str(bild))

            self.scanImageOld(bild[0])  # ,bild
            return True
        return ""


    def getImage(cam) -> np.ndarray:
        return np.frombuffer( cam.getImage() , np.uint8).reshape(cam.getHeight(), cam.getWidth(), 4)


    def countColour(img) -> list:
        '''
        Counts pixels of specific power
        Returns:
        list of pixels: red, orange, black, white
        '''
        lower_red = np.array([ 60,  0, 185,   0], dtype = "uint8")
        upper_red = np.array([100, 20, 240, 255], dtype = "uint8")
        mask_red:cv2.Mat = cv2.inRange(img, lower_red, upper_red)
        count_red = cv2.countNonZero(mask_red)

        lower_orange = np.array([0, 170, 185,   0], dtype = "uint8")
        upper_orange = np.array([20, 220, 240, 255], dtype = "uint8")
        mask_orange:cv2.Mat = cv2.inRange(img, lower_orange, upper_orange)
        count_orange = cv2.countNonZero(mask_orange)

        lower_black = np.array([ 0,  0,  0,   0], dtype = "uint8")
        upper_black = np.array([20, 20, 20, 255], dtype = "uint8")
        mask_black:cv2.Mat = cv2.inRange(img, lower_black, upper_black)
        count_black = cv2.countNonZero(mask_black)

        lower_white = np.array([200, 200, 200, 0  ], dtype = "uint8")
        upper_white = np.array([255, 255, 255, 255], dtype = "uint8")
        mask_white:cv2.Mat = cv2.inRange(img, lower_white, upper_white)
        count_white = cv2.countNonZero(mask_white)

        return[count_red, count_orange, count_black, count_white]

    def checkImg(self, img:np.ndarray) -> list:
        "@return Liste mit den Werten [x, y, w, h, area, ratio] des gefundenen Zeichens"
        or_img:np.ndarray = img.copy()      # Originalbild sichern
        o2_img:np.ndarray = img.copy()      # Originalbild sichern
        img:cv2.Mat = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) # Grayscale image
        img, thresh = cv2.threshold(img, 120, 255, cv2.THRESH_BINARY_INV) # Inverse threshold image (0-80 -> white; 80-255 -> black)
        contours, hierarchy = cv2.findContours(thresh, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE) # Find all shapes within thresholded image

        for cnt in contours:
            x, y, w, h = cv2.boundingRect(cnt)   # Find width and height of contour
            contArea = cv2.contourArea(cnt)   # Area covered by the shape
            ratio = w / h    # Calculate width to height ratio of contour

            if ((contArea > 90 and contArea < 900 and ratio > 0.5 and ratio < 1.5) or ( contArea > 35 and ratio > 0.95 and ratio < 1.05)) :
                if debug:
                    print("Bild x;y: " + str(x) + ";" + str(y) + "  w;h: " + str(w) + ";" + str(h))
                    print("Flaeche: " + str(contArea))
                    print("w/h Verhaeltnis: " + str(ratio))
                    pass

                colours:list = CamEvaluator.countColour(o2_img)
                print("Farben auf Kamera: " + str(colours))
                if colours == [0,0,0,0]: return ""

                return [x, y, w, h, contArea, ratio]
            else:
                if debug:
                    pass
                    print("Nichts")
                    print("Bild x;y: " + str(x) + ";" + str(y) + "  w;h: " + str(w) + ";" + str(h))
                    print("Flaeche: " + str(contArea))
                    print("w/h Verhaeltnis: " + str(ratio))
                    print("Nichts2")
        return []

    def scanImageOld(self, img_side:str):
        print("Bild auf Seite: " + str(img_side))
        MotionController.stop()
        delay(30)

        if img_side == "c":
            colours:list = CamEvaluator.countColour(CamEvaluator.getImage(cam_c))
            img_c = CamEvaluator.getImage(cam_c)

            robot.step(timestep)
            delay(1000)
            if(not self.scanSide(img_c, "c")):
                if self.scanWhite(self.crop_pos(img_c, 6, 20)):
                    j = 0
                    while robot.step(timestep) == 0 and not self.scanSide(img_c, "c") and j < 41:
                        img_c = CamEvaluator.getImage(cam_c)
                        j += 1
                elif self.scanWhite(self.crop_pos(img_c, 60, 20)):
                    j = 0
                    while robot.step(timestep) == 0 and not self.scanSide(img_c, "c") and j < 41:
                        img_c = CamEvaluator.getImage(cam_c)
                        j += 1

            MotionController.stop()
            robot.step(timestep)
            delay(2000)

            sign:str = self.getsign(colours)
            if (sign != ""):
              pass

            MotionController.forward()
            delay(500)

        if img_side == "r":
            colours:list = CamEvaluator.countColour(CamEvaluator.getImage(cam_r))
            img_r = CamEvaluator.getImage(cam_r)

            robot.step(timestep)
            delay(1000)
            if(not self.scanSide(img_r, "r")):
                if self.scanWhite(self.crop_pos(img_r, 6, 20)):
                    j = 0
                    while robot.step(timestep) == 0 and not self.scanSide(img_r, "r") and j < 41:
                        img_c = CamEvaluator.getImage(cam_r)
                        j += 1
                elif self.scanWhite(self.crop_pos(img_r, 60, 20)):
                    j = 0
                    while robot.step(timestep) == 0 and not self.scanSide(img_r, "r") and j < 41:
                        img_r = CamEvaluator.getImage(cam_r)
                        j += 1

            MotionController.stop()
            robot.step(timestep)
            delay(2000)

            sign:str = self.getsign(colours)
            if (sign != ""):
              pass

            MotionController.forward()
            delay(500)

        if img_side == "l":
            robot.step(timestep)
            delay(1000)
            MotionController.stop()
            robot.step(timestep)
            delay(2000)
            sign:str = self.getsign(colours)
            if (sign != ""):
              pass

            MotionController.forward()
            delay(500)

    def getsign(self, colours:list) -> str:
        if cam_c:
            img_c = CamEvaluator.getImage(cam_c)
            abst = self.abstand_c(img_c)
        if cam_r:
            img_r = CamEvaluator.getImage(cam_r)
            abst = self.abstand_r(img_r)

        if debug:
            print("abst")
            print(abst)

        if (abst[0] + abst[1]) > 32:
            return ""

        count_red = colours[0]
        count_orange = colours[1]
        count_black = colours[2]
        count_white = colours[3]

        if debug or True:
            print("Red:    " + str(count_red))
            print("Orange: " + str(count_orange))
            print("Black:  " + str(count_black))
            print("White:  " + str(count_white))
            pass

        if (count_black == 0 and count_white == 0 and count_red == 0 and count_orange == 0):
            return ""

        if debug: print("F, P, C, O")

        if (int(count_orange) > 5):
            EmitterCommunicator.sendPos("O")
        elif (int(count_red) > 5):
            EmitterCommunicator.sendPos("F")
        elif (700 < int(count_white) < 980) and (300 < int(count_black) < 550):
            EmitterCommunicator.sendPos("H")
        elif (230 < int(count_black) < 280) and (530 < int(count_white) < 600):
            EmitterCommunicator.sendPos("H")
        elif ( 700 < int(count_white) < 1200) and (240 < int(count_black) < 550):
            EmitterCommunicator.sendPos("U")
        elif (460 < int(count_black) < 500) and (1100 < int(count_white) < 1200):
            EmitterCommunicator.sendPos("U")
        elif (880 < int(count_white)) and (370 < int(count_black) < 480):
            EmitterCommunicator.sendPos("S")
        elif (160 < int(count_black) < 480) and (430 < int(count_white) < 1000):
            EmitterCommunicator.sendPos("S")
        elif (int(count_black) >= int(count_white)) and count_white > 10 and count_black > 20:
            EmitterCommunicator.sendPos("C")
        elif (int(count_orange == 0)) and (int(count_red == 0)) and (int(count_black < 10)) and (60 < int(count_white) < 300) :
            EmitterCommunicator.sendPos("P")
        else:
            print("Nicht erkennbar")
            pass
        if count_white > 0 and count_black > 0:
            pass

        try:
            img_c:np.ndarray = np.frombuffer(cam_c.getImage(), np.uint8).reshape((cam_c.getHeight(), cam_c.getWidth(), 4))
            data:list = self.checkImg(img_c)

            if len(data) < 3:
                return ""
            img_crop:np.ndarray = img_c[data[1]:data[1] + data[3] /2, data[0]:data[0] + data[2] /2]
            lower = np.array([200, 200, 200, 0  ], dtype = "uint8")
            upper = np.array([255, 255, 255, 255], dtype = "uint8")
            mask:cv2.Mat = cv2.inRange(img_crop, lower, upper)
            count = cv2.countNonZero(mask)

            if debug: print ("non zero"+count)
        except:
            return ""

        return "U"

    def crop_pos(self, img:np.ndarray, posX, posY) -> np.ndarray:
        y,x = img.shape[0], img.shape[1]
        if posY <= y or posX <= x:
            return img[posY:posY+1,posX:posX+1]
        else:
            robot.step(timestep)
            return None

    def crop_center(img:np.ndarray) -> np.ndarray:
        return CamEvaluator().crop_pos(img, 32, 20)

    def crop_right(img:np.ndarray, cropx:int, cropy:int):
        y,x = img.shape[0], img.shape[1]
        startx = (x-x//4)-(cropx//2)
        starty = y//2-(cropy//2)
        return img[starty:starty+cropy,startx:startx+cropx]

    def crop_left(img:np.ndarray, cropx:int, cropy:int):
        y,x = img.shape[0], img.shape[1]
        startx = (x-(3*x//4))-(cropx//2)
        starty = y//2-(cropy//2)
        return img[starty:starty+cropy,startx:startx+cropx]

    def text(self, img) -> str:
        return ""

    def scanSide(self, img:np.ndarray, side:str) -> bool:
        if side == "r":
            img_new:np.ndarray = CamEvaluator.crop_center(img)
        elif side == "c":
            img_new:np.ndarray = CamEvaluator.crop_center(img)
        elif side == "l":
            img_new:np.ndarray = CamEvaluator.crop_center(img)
        else:
            pass
        return self.scanWhite(img_new)

    def scanWhite(self, img_new:np.ndarray) -> bool:
        if img_new.size == 0:
            return False
        print(img_new [0, 0])
        b, g, r, a = img_new[0, 0]
        if (b > 200) and (g > 200) and (r > 200):
            return True
        return False

    def scanColor(self, img_new:np.ndarray) -> str:
        b, g, r, a = img_new[0, 0]
        if (b > 200) and (g > 200) and (r > 200):
            return "w"
        if ( 65 < b < 85) and (0 < g < 15) and (190 < r < 210):
            return "r"
        if ( 0 < b < 10) and (180 < g < 200) and (190 < r < 215):
            return "g"
        if ( 0 < b < 15) and (0 < g < 15) and (0 < r < 15):
            return "s"
        return ""

    def abstand_c(self, img_c):
        place, dirpx, direction = 0, 0, "r"
        while robot.step(timestep) == 0 and place<32 and self.scanWhite(self.crop_pos(img_c, 32+place, 20)) and self.scanWhite(self.crop_pos(img_c, 32-place, 20)):
            place += 1
        while robot.step(timestep) == 0 and place<32 and (self.scanWhite(self.crop_pos(img_c, 32+place+dirpx, 20)) or self.scanWhite(self.crop_pos(img_c, 32-place-dirpx, 20))):
            dirpx += 1
        if dirpx != 0:
            if self.scanWhite(self.crop_pos(img_c, 32-place, 20)):
                direction = "l"
        else:
            direction = ""
        return [place, dirpx, direction]

    def abstand_l(self, img_l):
        place, dirpx, direction = 0, 0, "r"
        while robot.step(timestep) == 0 and place<32 and self.scanWhite(self.crop_pos(img_l, 32+place, 20)) and self.scanWhite(self.crop_pos(img_l, 32-place, 20)):
            place += 1
        while robot.step(timestep) == 0 and place<32 and (self.scanWhite(self.crop_pos(img_l, 32+place+dirpx, 20)) or self.scanWhite(self.crop_pos(img_l, 32-place-dirpx, 20))):
            dirpx += 1
        if dirpx != 0:
            if self.scanWhite(self.crop_pos(img_l, 32-place, 20)):
                direction = "l"
        else:
            direction = ""
        return [place, dirpx, direction]

    def abstand_r(self, img_r):
        place, dirpx, direction = 0, 0, "r"
        while robot.step(timestep) == 0 and place<32 and self.scanWhite(self.crop_pos(img_r, 32+place, 20)) and self.scanWhite(self.crop_pos(img_r, 32-place, 20)):
            place += 1
        while robot.step(timestep) == 0 and place<32 and (self.scanWhite(self.crop_pos(img_r, 32+place+dirpx, 20)) or self.scanWhite(self.crop_pos(img_r, 32-place-dirpx, 20))):
            dirpx += 1
        if dirpx != 0:
            if self.scanWhite(self.crop_pos(img_r, 32-place, 20)):
                direction = "l"
        else:
            direction = ""
        return [place, dirpx, direction]

camE = CamEvaluator()

class MapingFullWalls2x:

    def getRotation(offset=0):
        global yaw
        _, _, yaw = inertialUnit.getRollPitchYaw()
        return (round((math.degrees(yaw) + offset) / 90) * 90) % 360

    def mapWallCode(rotation, i):
        if i in (1, 14):
            return 1
        if i == 10:
            return 14 if rotation in (0, 180) else 15
        idx = rotation // 90
        if i in (2, 11, 15):
            return [4, 3, 6, 2][idx]
        if i in (3, 12, 16):
            return [6, 2, 4, 3][idx]
        if i in (7, 13, 17):
            return [7, 9, 8, 10][idx]
        return i

    def updateMap():
        mapX2x, mapZ2x = MapingFullWalls2x.addTileToArray()
        scans = [
            (0,   LidarEvaluator.checkFrontWall(), LidarEvaluator.checkMidFrontWall(), LidarEvaluator.checkFarFrontWall()),
            (270, LidarEvaluator.checkRightWall(), LidarEvaluator.checkMidRightWall(), LidarEvaluator.checkFarRightWall()),
            (180, LidarEvaluator.checkBackWall(),  LidarEvaluator.checkMidBackWall(),  LidarEvaluator.checkFarBackWall()),
            (90,  LidarEvaluator.checkLeftWall(),  LidarEvaluator.checkMidLeftWall(),  LidarEvaluator.checkFarLeftWall()),
        ]
        for angle, near, mid, far in scans:
            mapX2x, mapZ2x = MotionController.get2xMapCoordinates(gps.getValues()[0], gps.getValues()[2])

            if MapingFullWalls2x.addWallsToArray(angle, near, mapX2x, mapZ2x) != 1:
                if MapingFullWalls2x.addMidWallsToArray(angle, mid, mapX2x, mapZ2x) not in (14, 15):
                    MapingFullWalls2x.addFarWallsToArray(angle, far, mapX2x, mapZ2x)

        MapingFullWalls2x.addRoundedWallsToArray()

    def checkWall(direction):
        angles = {"front": 0, "right": 270, "back": 180, "left": 90}
        if direction not in angles:
            return 1
        mapX2x, mapZ2x = MotionController.get2xMapCoordinates(gps.getValues()[0], gps.getValues()[2])
        rotation = MapingFullWalls2x.getRotation(angles[direction])
        if rotation == 0:
            positions = [(mapX2x, mapZ2x - 1), (mapX2x, mapZ2x - 2)]
        elif rotation == 90:
            positions = [(mapX2x - 1, mapZ2x), (mapX2x - 2, mapZ2x)]
        elif rotation == 180:
            positions = [(mapX2x, mapZ2x + 1), (mapX2x, mapZ2x + 2)]
        else:
            positions = [(mapX2x + 1, mapZ2x), (mapX2x + 2, mapZ2x)]
        for index, (x, z) in enumerate(positions):
            if 0 <= z < len(map2x) and 0 <= x < len(map2x[0]):
                value = map2x[z][x]
                if index == 0 and value in (1, 2, 3, 4, 6, 7, 8, 9, 10, 14, 15, 18):
                    return value
                if index == 1 and value not in (-1, 0, 5):
                    return value
        return 0

    def addWallsToArray(direction, i, mapX2x, mapZ2x):
        rotation = MapingFullWalls2x.getRotation(direction)
        i = MapingFullWalls2x.mapWallCode(rotation, i)
        if rotation == 0:
            x, z = mapX2x, mapZ2x - 1
        elif rotation == 90:
            x, z = mapX2x - 1, mapZ2x
        elif rotation == 180:
            x, z = mapX2x, mapZ2x + 1
        else:
            x, z = mapX2x + 1, mapZ2x
        if 0 <= z < len(map2x) and 0 <= x < len(map2x[0]):
            oldValue = map2x[z][x]
            if i != 0:
                if oldValue in (-1, 0, 18) or (oldValue in (2, 3, 4, 6, 7, 8, 9, 10) and i == 1):
                    map2x[z][x] = i
            elif oldValue in (-1, 18):
                map2x[z][x] = 0
        return i

    def writeDistantWall(direction, i, stepOffset, mapX2x, mapZ2x):
        rotation = MapingFullWalls2x.getRotation(direction)
        if i != 0:
            i = MapingFullWalls2x.mapWallCode(rotation, i)

        if rotation == 0:
            x, z = mapX2x, mapZ2x - stepOffset
        elif rotation == 90:
            x, z = mapX2x - stepOffset, mapZ2x
        elif rotation == 180:
            x, z = mapX2x, mapZ2x + stepOffset
        else:
            x, z = mapX2x + stepOffset, mapZ2x

        if i == 0:
            if 0 <= z < len(map2x) and 0 <= x < len(map2x[0]):
                if map2x[z][x] == 18:
                    map2x[z][x] = 0
            return 0

        while not (0 <= z < len(map2x) and 0 <= x < len(map2x[0])):
            if x < 0:
                MapingFullWalls2x.expandLeft2x()
            elif z < 0:
                MapingFullWalls2x.expandUp2x()
            elif z >= len(map2x):
                MapingFullWalls2x.expandDown2x()
            elif x >= len(map2x[0]):
                MapingFullWalls2x.expandRight2x()

            mapX2x, mapZ2x = MotionController.get2xMapCoordinates(gps.getValues()[0], gps.getValues()[2])
            if rotation == 0:
                x, z = mapX2x, mapZ2x - stepOffset
            elif rotation == 90:
                x, z = mapX2x - stepOffset, mapZ2x
            elif rotation == 180:
                x, z = mapX2x, mapZ2x + stepOffset
            else:
                x, z = mapX2x + stepOffset, mapZ2x

        if i == 1:
            i = 18
        if map2x[z][x] == -1:
            map2x[z][x] = i
        return i

    def addMidWallsToArray(direction, i, mapX2x, mapZ2x):
        return MapingFullWalls2x.writeDistantWall(direction, i, 2, mapX2x, mapZ2x)

    def addFarWallsToArray(direction, i, mapX2x, mapZ2x):
        return MapingFullWalls2x.writeDistantWall(direction, i, 3, mapX2x, mapZ2x)

    def addTileToArray():
        mapX2x, mapZ2x = MotionController.get2xMapCoordinates(gps.getValues()[0], gps.getValues()[2])
        if mapX2x < 1:
            MapingFullWalls2x.expandLeft2x()
            mapX2x, mapZ2x = MotionController.get2xMapCoordinates(gps.getValues()[0], gps.getValues()[2])
        if mapZ2x < 1:
            MapingFullWalls2x.expandUp2x()
            mapX2x, mapZ2x = MotionController.get2xMapCoordinates(gps.getValues()[0], gps.getValues()[2])
        if mapZ2x >= len(map2x):
            MapingFullWalls2x.expandDown2x()
        if mapX2x >= len(map2x[0]):
            MapingFullWalls2x.expandRight2x()
        if map2x[mapZ2x][mapX2x] == -1:
            map2x[mapZ2x][mapX2x] = 0
        return mapX2x, mapZ2x

    def expandRight2x():
        for row in map2x: row.extend([-1, -1])
        MappingTiles1x.expandRight1x()

    def expandLeft2x():
        global originPosX

        for row in map2x:
            row[:0] = [-1, -1]

        originPosX -= distanceTile

        MappingTiles1x.expandLeft1x()

    def expandDown2x():
        map2x.append([-1] * len(map2x[0])); map2x.append([-1] * len(map2x[0]))
        MappingTiles1x.expandDown1x()

    def expandUp2x():
        global originPosZ
        map2x.insert(0, [-1] * len(map2x[0])); map2x.insert(0, [-1] * len(map2x[0]))
        originPosZ -= distanceTile
        MappingTiles1x.expandUp1x()

    def getRobotCorners(mapX2x, mapZ2x, rotation):
        corners = {
            0:   [(-1, -1), (1, -1), (1, 1), (-1, 1)],
            90:  [(-1, 1),  (-1, -1), (1, -1), (1, 1)],
            180: [(1, 1),   (-1, 1),  (-1, -1), (1, -1)],
            270: [(1, -1),  (1, 1),   (-1, 1),  (-1, -1)],
        }
        name = ("front_left", "front_right", "back_right", "back_left")
        coords = corners[rotation % 360]
        return {name[i]: (mapX2x + coords[i][0], mapZ2x + coords[i][1]) for i in range(4)}

    def addRoundedWallsToArray():
        rotation = MapingFullWalls2x.getRotation()
        for corner_name in ("front_left", "front_right", "back_left", "back_right"):
            detection = LidarEvaluator.checkRoundedCorner(corner_name)
            if detection == 0:
                continue
            mapX2x, mapZ2x = MotionController.get2xMapCoordinates(gps.getValues()[0], gps.getValues()[2])
            cx, cz = MapingFullWalls2x.getRobotCorners(mapX2x, mapZ2x, rotation)[corner_name]
            while cx < 0 or cz < 0 or cz >= len(map2x) or cx >= len(map2x[0]):
                if cx < 0: MapingFullWalls2x.expandLeft2x()
                elif cz < 0: MapingFullWalls2x.expandUp2x()
                elif cz >= len(map2x): MapingFullWalls2x.expandDown2x()
                elif cx >= len(map2x[0]): MapingFullWalls2x.expandRight2x()
                mapX2x, mapZ2x = MotionController.get2xMapCoordinates(gps.getValues()[0], gps.getValues()[2])
                cx, cz = MapingFullWalls2x.getRobotCorners(mapX2x, mapZ2x, rotation)[corner_name]
            code = 20 if detection == 2 else 21
            old = map2x[cz][cx]
            if old in (-1, 0, 18):
                map2x[cz][cx] = code
            elif old == 21 and detection == 2:
                map2x[cz][cx] = 20

    def printMap2x():
        for row in map2x:
            print(row)


class MappingTiles1x:

    def updateTile(tileType="unknown", pic=None):
        tile = MappingTiles1x.getTile()
        tile.visited = True

        if tileType != "unknown":
            tile.tileType = tileType

        if pic is not None:
            tile.pic = pic

    def updateFrontTile(tileType, pic=None):
        mapX1x, mapZ1x = MotionController.get1xMapCoordinates(gps.getValues()[0], gps.getValues()[2])

        rotation = MapingFullWalls2x.getRotation()
        offsets = {
            0: (0, -1),
            90: (-1, 0),
            180: (0, 1),
            270: (1, 0)
        }

        dx, dz = offsets[rotation]
        nx, nz = mapX1x + dx, mapZ1x + dz

        while nx < 0 or nz < 0 or nx >= len(map1x[0]) or nz >= len(map1x):

            if nx < 0:
                MapingFullWalls2x.expandLeft2x()
            elif nz < 0:
                MapingFullWalls2x.expandUp2x()
            elif nx >= len(map1x[0]):
                MapingFullWalls2x.expandRight2x()
            elif nz >= len(map1x):
                MapingFullWalls2x.expandDown2x()

            mapX1x, mapZ1x = MotionController.get1xMapCoordinates(gps.getValues()[0], gps.getValues()[2])

            nx, nz = mapX1x + dx, mapZ1x + dz

        tile = map1x[nz][nx]
        tile.tileType = tileType

        if pic is not None:
            tile.pic = pic

    def getTile():
        mapX1x, mapZ1x = MotionController.get1xMapCoordinates(gps.getValues()[0], gps.getValues()[2])

        if mapX1x < 0:
            MapingFullWalls2x.expandLeft2x()
            mapX1x, mapZ1x = MotionController.get1xMapCoordinates(gps.getValues()[0], gps.getValues()[2])

        if mapZ1x < 0:
            MapingFullWalls2x.expandUp2x()
            mapX1x, mapZ1x = MotionController.get1xMapCoordinates(gps.getValues()[0], gps.getValues()[2])

        if mapX1x >= len(map1x[0]):
            MapingFullWalls2x.expandRight2x()

        if mapZ1x >= len(map1x):
            MapingFullWalls2x.expandDown2x()

        return map1x[mapZ1x][mapX1x]

    def getFrontTile():
        mapX1x, mapZ1x = MotionController.get1xMapCoordinates(gps.getValues()[0], gps.getValues()[2])

        rotation = MapingFullWalls2x.getRotation()
        offsets = {
            0: (0, -1),
            90: (-1, 0),
            180: (0, 1),
            270: (1, 0)
        }

        dx, dz = offsets[rotation]
        nx, nz = mapX1x + dx, mapZ1x + dz

        if 0 <= nz < len(map1x) and 0 <= nx < len(map1x[0]):
            return map1x[nz][nx]

        return None

    def getPastTile():
        mapX1x, mapZ1x = MotionController.get1xMapCoordinates(gps.getValues()[0], gps.getValues()[2])

        rotation = MapingFullWalls2x.getRotation()
        offsets = {
            0: (0, -1),
            90: (-1, 0),
            180: (0, 1),
            270: (1, 0)
        }

        dx, dz = offsets[rotation]
        nx, nz = mapX1x - dx, mapZ1x - dz

        if 0 <= nz < len(map1x) and 0 <= nx < len(map1x[0]):
            return map1x[nz][nx]

        return None


    def isOnContact():
        tile = MappingTiles1x.getTile()
        return tile is not None and tile.tileType == "Contact"    

    def isOnTransition():
        tile = MappingTiles1x.getTile()
        return tile is not None and tile.tileType in ["blue", "yellow", "green", "purple", "orange", "red"]   

    def getTransition():
        tile = MappingTiles1x.getTile()
        return tile.tileType[0]

    def isHoleInFront():
        tile = MappingTiles1x.getFrontTile()
        return tile is not None and tile.tileType == "hole"

    def expandRight1x():
        for row in map1x:
            row.append(Tile())

    def expandLeft1x():
        for row in map1x:
            row.insert(0, Tile())

    def expandDown1x():
        map1x.append([Tile() for _ in range(len(map1x[0]))])

    def expandUp1x():
        map1x.insert(0, [Tile() for _ in range(len(map1x[0]))])

    def printMap1x():
        for row in map1x:
            print([(t.tileType, t.visited, t.pic) for t in row])



class Tile:
    def __init__(self, visited=False, tileType="unknown", pic=None):
        self.visited = visited
        self.tileType = tileType
        self.pic = pic

class finalMapping:

    def addRoundedWallsToFinalMap():
        for row in range(1, len(map2x) - 1, 2):
            for col in range(1, len(map2x[0]) - 1, 2):
                val = map2x[row][col]
                if val not in (7, 8, 9, 10):
                    continue

                left, right = map2x[row][col - 1], map2x[row][col + 1]
                up, down = map2x[row - 1][col], map2x[row + 1][col]
                r2, c2 = row * 2, col * 2

                if left in (2, 3, 7, 8) and right in (2, 3, 7, 8):
                    finalMap[r2][c2 - 2] = '0'
                    finalMap[r2][c2 - 1] = '1'
                    finalMap[r2][c2] = '1'
                    finalMap[r2][c2 + 1] = '1'
                    finalMap[r2][c2 + 2] = '0'
                elif up in (4, 6, 9, 10) and down in (4, 6, 9, 10):
                    finalMap[r2 - 2][c2] = '0'
                    finalMap[r2 - 1][c2] = '1'
                    finalMap[r2][c2] = '1'
                    finalMap[r2 + 1][c2] = '1'
                    finalMap[r2 + 2][c2] = '0'

    def convertMap2xToFinalMap():
        finalMap.clear()
        for _ in range((len(map2x) - 1) * 2 + 1):
            finalMap.append(['0'] * ((len(map2x[0]) - 1) * 2 + 1))

        startFinalMapX, startFinalMapZ = MotionController.get2xMapCoordinates(initX, initZ)
        finalMapping.setTileFinalMap(startFinalMapX * 2, startFinalMapZ * 2, '5')
        finalMapping.addWallsToFinalMap()
        finalMapping.addRoundedWallsToFinalMap()

    def addWallsToFinalMap():
        for row in range(len(map2x)):
            for col in range(len(map2x[0])):
                val = map2x[row][col]
                r2, c2 = row * 2, col * 2

                if val in (1, 18):
                    for k in range(-2, 3):
                        if row % 2 == 0:
                            finalMap[r2][c2 + k] = '1'
                        else:
                            finalMap[r2 + k][c2] = '1'
                elif val == 14:
                    for k in range(-2, 3):
                        finalMap[r2][c2 + k] = '1'
                elif val == 15:
                    for k in range(-2, 3):
                        finalMap[r2 + k][c2] = '1'
                elif val in (2, 7):
                    for k in range(-2, 1):
                        finalMap[r2 + k][c2] = '1'
                elif val in (3, 8):
                    for k in range(0, 3):
                        finalMap[r2 + k][c2] = '1'
                elif val in (4, 9):
                    for k in range(-2, 1):
                        finalMap[r2][c2 + k] = '1'
                elif val in (6, 10):
                    for k in range(0, 3):
                        finalMap[r2][c2 + k] = '1'

    def setTileFinalMap(MapX, MapZ, i):
        finalMap[MapZ - 1][MapX - 1] = i
        finalMap[MapZ - 1][MapX + 1] = i
        finalMap[MapZ + 1][MapX - 1] = i
        finalMap[MapZ + 1][MapX + 1] = i

    def addOuterWalls():
        for col in range(len(finalMap[0])):
            finalMap[0][col] = '1'
            finalMap[-1][col] = '1'

        for row in range(len(finalMap)):
            finalMap[row][0] = '1'
            finalMap[row][-1] = '1'

    def addAllTiles():
        for row in range(len(map1x)):
            for col in range(len(map1x[0])):
                tile = map1x[row][col]
                if tile.tileType == "hole":
                    finalMapping.setTileFinalMap(col * 4 + 2, row * 4 + 2, '2')
                elif tile.tileType == "Swamp":
                    finalMapping.setTileFinalMap(col * 4 + 2, row * 4 + 2, '3')
                elif tile.tileType == "Checkpoint":
                    finalMapping.setTileFinalMap(col * 4 + 2, row * 4 + 2, '4')
                elif tile.tileType == "Start":
                    finalMapping.setTileFinalMap(col * 4 + 2, row * 4 + 2, '5')
                elif tile.tileType == "Connector":
                    finalMapping.setTileFinalMap(col * 4 + 2, row * 4 + 2, 'k')
                elif tile.tileType == "blue":
                    finalMapping.setTileFinalMap(col * 4 + 2, row * 4 + 2, 'b')
                elif tile.tileType == "purple":
                    finalMapping.setTileFinalMap(col * 4 + 2, row * 4 + 2, 'p')
                elif tile.tileType == "yellow":
                    finalMapping.setTileFinalMap(col * 4 + 2, row * 4 + 2, 'y')
                elif tile.tileType == "orange":
                    finalMapping.setTileFinalMap(col * 4 + 2, row * 4 + 2, 'o')
                elif tile.tileType == "green":
                    finalMapping.setTileFinalMap(col * 4 + 2, row * 4 + 2, 'g')
                elif tile.tileType == "red":
                    finalMapping.setTileFinalMap(col * 4 + 2, row * 4 + 2, 'r')
                elif tile.tileType == "Contact":
                    finalMapping.setTileFinalMap(col * 4 + 2, row * 4 + 2, 'k')

    def printFinalMap():
        for row in finalMap:
            print(row)

class Strategies:
    def LeftToRightWallStrategy():
        if not hasattr(Strategies, "followLeft"):
            Strategies.followLeft = True

        #Follow the left wall.
        if Strategies.followLeft:

            if MovementEvaluator.checkWall("right") != 0:
                Strategies.followLeft = False
                Strategies.RightHandStrategyStep()
                return

            if MovementEvaluator.checkWall("left") == 0:
                MotionController.ninetyDegreeRotation("left")
                if not MappingTiles1x.isHoleInFront():
                    MotionController.moveStep()
                    return
                else:
                    MotionController.ninetyDegreeRotation("right")

            if MovementEvaluator.checkWall("front") == 0:
                if not MappingTiles1x.isHoleInFront():
                    MotionController.moveStep()
                    return

            if MovementEvaluator.checkWall("right") == 0:
                MotionController.ninetyDegreeRotation("right")
                if not MappingTiles1x.isHoleInFront():
                    MotionController.moveStep()
                    return
                else:
                    MotionController.ninetyDegreeRotation("left")

            MotionController.ninetyDegreeRotation("right")
            MotionController.ninetyDegreeRotation("right")
            if not MappingTiles1x.isHoleInFront():
                MotionController.moveStep()
            return
        else:
            #Follow the right wall.
            Strategies.RightHandStrategyStep()

    def RightHandStrategy():
        rangeImage = lidar.getRangeImage(); # Step 4: Retrieve the range image      
        #überprüfe vorne und vorne auf linker sowie rechter Seite


        while not LidarEvaluator.checkFrontWall() and robot.step(timestep) != -1:
            MotionController.forward()
            print('drehen abgeschlossen')
        while LidarEvaluator.checkRightWall() and LidarEvaluator.checkFrontWall() and robot.step(timestep) != -1:
            MotionController.turnLeft()
        while LidarEvaluator.checkLeftWall() and LidarEvaluator.checkFrontWall() and robot.step(timestep) != -1:
            MotionController.turnRight()
    
    def RightHandStrategyStep():
        room_tracker.checkTransition()
        logging.info(f'onTransition: {room_tracker.onTransition}; room: {room_tracker.room}')
        if MovementEvaluator.checkWall("right") == 0:
            MotionController.ninetyDegreeRotation("right")
            if not MappingTiles1x.isHoleInFront():
                MotionController.moveStep()
                return
            else:
                MotionController.ninetyDegreeRotation("left")

        if MovementEvaluator.checkWall("front") == 0:
            if not MappingTiles1x.isHoleInFront():
                MotionController.moveStep()
                return

        if MovementEvaluator.checkWall("left") == 0:
            MotionController.ninetyDegreeRotation("left")
            if not MappingTiles1x.isHoleInFront():
                MotionController.moveStep()
                return
            else:
                MotionController.ninetyDegreeRotation("right")

        MotionController.ninetyDegreeRotation("right")
        MotionController.ninetyDegreeRotation("right")
        if not MappingTiles1x.isHoleInFront():
            MotionController.moveStep()

    def LeftHandStrategyStep():
        if MovementEvaluator.checkWall("left") == 0:
            MotionController.ninetyDegreeRotation("left")
            if not MappingTiles1x.isHoleInFront():
                MotionController.moveStep()
                return
            else:
                MotionController.ninetyDegreeRotation("right")

        if MovementEvaluator.checkWall("front") == 0:
            if not MappingTiles1x.isHoleInFront():
                MotionController.moveStep()
                return

        if MovementEvaluator.checkWall("right") == 0:
            MotionController.ninetyDegreeRotation("right")
            if not MappingTiles1x.isHoleInFront():
                MotionController.moveStep()
                return
            else:
                MotionController.ninetyDegreeRotation("left")

        MotionController.ninetyDegreeRotation("right")
        MotionController.ninetyDegreeRotation("right")
        if not MappingTiles1x.isHoleInFront():
            MotionController.moveStep()

class RoomTracker:
    def __init__(self):
        self.room = 1
        self.entry_tile = None
        self.onTransition = False
        self.transition = None
        self.passages = {
            "b": {1, 2}, "y": {1, 3}, "g": {1, 4},
            "p": {2, 3}, "o": {2, 4}, "r": {3, 4},
        }

    def checkTransition(self):
        if self.onTransition:
            if MappingTiles1x.getTile() != self.entry_tile:
                roomA, roomB = self.passages[self.transition]
                if roomA == self.room:
                    self.room = roomB
                else:
                    self.room = roomA
            self.onTransition = False
        else:
            self.onTransition = MappingTiles1x.isOnTransition()
            if self.onTransition:
                self.transition = MappingTiles1x.getTransition()
                self.entry_tile = MappingTiles1x.getPastTile()

    def reset(self, checkpoint):
        self.room = None # TODO: get room of reseted checkpoint
        self.entry_tile = None

room_tracker = RoomTracker()
handler = logging.StreamHandler()
handler.setFormatter(ColorFormatter("%(levelname)s: %(message)s"))
logging.basicConfig(level=logging.INFO, handlers=[handler])
MotionController.stop()
delayTicks(5)
originPosX = gps.getValues()[0]
originPosZ = gps.getValues()[2]
initX, initZ = MotionController.getTile(gps.getValues()[0], gps.getValues()[2])
map1x = [[Tile()]]
MappingTiles1x.updateTile("Start")
MapingFullWalls2x.updateMap()

battery = ReceiverCommunicator.checkBattery()
while robot.step(timestep) != -1 and not lopTriggered and robot.getTime() < 470 - (10 * timestep / 1000) and (battery is None or battery > 10.0): #or stops after only 10s are left to give the map
    if MappingTiles1x.isOnContact() and (battery is None or battery < 50.0):
        delay(6000)
    MappingTiles1x.getTile().visited = True
    if room_tracker.room == 4:
        logging.info("room4algo")
        Strategies.RightHandStrategy()
    else:
        Strategies.RightHandStrategyStep()

    battery = ReceiverCommunicator.checkBattery()
    if battery is not None:
        print(f"Battery level: {battery}")

    lopTriggered = ReceiverCommunicator.checkLoP()
	
    if MappingTiles1x.getTile().tileType == "Start":
        break
MapingFullWalls2x.printMap2x()
MappingTiles1x.printMap1x()
finalMapping.convertMap2xToFinalMap()
finalMapping.addOuterWalls()
finalMapping.addAllTiles()
finalMapping.printFinalMap()
EmitterCommunicator.sendMap()
robot.step(timestep)
