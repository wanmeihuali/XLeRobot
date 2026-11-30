
from PIL import Image
im=Image.open('/Users/kuangyuansun/development/XLeRobot/arm_assembly3d/shot2.png')
im.crop((330,250,700,660)).resize((740,820)).save('/Users/kuangyuansun/development/XLeRobot/arm_assembly3d/crop2.png')
print('ok')
