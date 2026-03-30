using Cognex.VisionPro;
using Cognex.VisionPro.ImageFile;
using Cognex.VisionPro3D;
using Percipio.Basalt.Camera;
using Percipio.Basalt.Core;
using Percipio.Basalt.Internal.PInvoke;
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using System.Drawing;
using System.Drawing.Imaging;

namespace PercipioCameraDemo
{
    internal class Program
    {
        static unsafe CogImage16Range Create16Range(BasaltImageFrame frame)
        {
            if (frame == null) throw new ArgumentNullException("frame");
            if (frame.depthImg == null) throw new Exception("Depth image is null.");

            int width = frame.depthImg.Width;
            int height = frame.depthImg.Height;
        
            CogImage16Grey cogImage16Grey = new CogImage16Grey(width, height);
            ICogImage16PixelMemory image16PixelMemory = cogImage16Grey.Get16GreyPixelMemory((CogImageDataModeConstants)3, 0, 0, width, height);

            CogImage8Grey cogImage8Grey = new CogImage8Grey(width, height);
            ICogImage8PixelMemory image8PixelMemory = cogImage8Grey.Get8GreyPixelMemory((CogImageDataModeConstants)3, 0, 0, width, height);

            ushort* image16Ptr = (ushort*)image16PixelMemory.Scan0.ToPointer();
            byte* image8Ptr = (byte*)image8PixelMemory.Scan0.ToPointer();

            ushort* depthImagePtr = (ushort*)frame.depthImg.Data().ToPointer();
            // Depth mask is optional; when missing, all pixels are considered valid (255).
            byte* depthMaskImagePtr = frame.depthMaskImg != null ? (byte*)frame.depthMaskImg.Data().ToPointer() : null;
            for (int row = 0; row < image16PixelMemory.Height; ++row)
            {
                for (int column = 0; column < image16PixelMemory.Width; ++column)
                {
                    *image8Ptr = depthMaskImagePtr != null ? depthMaskImagePtr[row * width + column] : (byte)255;
                    ++image8Ptr;
                    *image16Ptr = depthImagePtr[row * width + column];
                    ++image16Ptr;
                }
                image16Ptr += image16PixelMemory.Stride - image16PixelMemory.Width;
                image8Ptr += image8PixelMemory.Stride - image8PixelMemory.Width;
            }

            image16PixelMemory.Dispose();
            image8PixelMemory.Dispose();
            
            double xPitch = frame.scaleX != 0 ? frame.scaleX : 1.0;
            double yPitch = frame.scaleY != 0 ? frame.scaleY : 1.0;
            double zPitch = 1.0;

            double cx = (width - 1) / 2.0;
            double cy = (height - 1) / 2.0;

            Cog3DTransformLinear imageToWorld = new Cog3DTransformLinear(
                new Cog3DMatrix3x3(xPitch, 0, 0, 0, yPitch, 0, 0, 0, zPitch),
                new Cog3DVect3(cx, cy, 0)
            ).Inverse();
            return new CogImage16Range(cogImage16Grey, cogImage8Grey, imageToWorld);
        }

        static void TestTrigger(CameraSingle cameraSingle)
        {
            uint resolution = CameraSingle.ImageMode(TY_PIXEL_FORMAT_LIST.TY_PIXEL_FORMAT_DEPTH16, TY_RESOLUTION_MODE_LIST.TY_RESOLUTION_MODE_640x480);
            int ret = cameraSingle.SetEnum((int)EnDeviceComponent.TY_COMPONENT_DEPTH_CAM, (int)En_FEATURE_ID.TY_ENUM_IMAGE_MODE, resolution);
            Console.WriteLine($"SetEnum ret: {ret}");

            BASALT_DEVICE_CONFIGURE_INFO info = new BASALT_DEVICE_CONFIGURE_INFO(true);
            ret = cameraSingle.configureComponent(ref info);
            Console.WriteLine($"configureComponent ret: {ret}");

            cameraSingle.SetScaleUnit(0.5f);
            float scale = cameraSingle.GetScaleUnit();
            Console.WriteLine($"GetScaleUnit scale = {scale}");

            int mode = (int)En_TRIGGER_MODE.TY_TRIGGER_MODE_SLAVE;
            ret = cameraSingle.SetTriggerMode(ref mode);
            Console.WriteLine($"SetTriggerMode = ret: {ret}");

            ret = cameraSingle.startCapture();
            Console.WriteLine($"start capture ret: {ret}");
            cameraSingle.sendSoftTrigger();

            Console.WriteLine($"fetchFrame 1 --- 1");
            var frame = cameraSingle.fetchFrame(2000, 2000);
            Console.WriteLine($"frame 1 errorcode: {frame.errorcode}");

            CogImage16Range colImg16 = Create16Range(frame);
            CogImageFile cogImageFile = new CogImageFile();
            cogImageFile.Open("depth.idb", CogImageFileModeConstants.Write);
            cogImageFile.Append(colImg16);

            var depthStep = frame.depthImg.Step();
            var maskStep = frame.depthMaskImg.Step();
            Int64 depthSize = frame.depthImg.DataEnd().ToInt64() - frame.depthImg.Data().ToInt64();
            Int64 maskSize = frame.depthMaskImg.DataEnd().ToInt64() - frame.depthMaskImg.Data().ToInt64();

            ret = cameraSingle.stopCapture();
            Console.WriteLine($"{frame.depthImg.Width} x {frame.depthImg.Height}");
            Console.WriteLine($"stop capture 1 ret: {ret}");

            ret = cameraSingle.close();
            Console.WriteLine($"close ret: {ret}");
            Console.ReadKey();
        }

        static void TestRegistration(CameraSingle cam)
        {
            Console.WriteLine($" --- TestRegistration --- ");
            int ret;

            uint resolution = CameraSingle.ImageMode(TY_PIXEL_FORMAT_LIST.TY_PIXEL_FORMAT_DEPTH16, TY_RESOLUTION_MODE_LIST.TY_RESOLUTION_MODE_640x480);
            ret = cam.SetEnum((int)EnDeviceComponent.TY_COMPONENT_DEPTH_CAM, (int)En_FEATURE_ID.TY_ENUM_IMAGE_MODE, resolution);

            BASALT_DEVICE_CONFIGURE_INFO info = new BASALT_DEVICE_CONFIGURE_INFO(true);
            ret = cam.configureComponent(ref info);
            Console.WriteLine($"configureComponent ret = {ret}");

            ret = cam.SetRegistration(ERegistrationMode.ERM_RAW);
            ret = cam.SetScaleUnit(0.1f);

            bool autoAWB = false;
            ret = cam.GetBool((int)EnDeviceComponent.TY_COMPONENT_RGB_CAM, (int)En_FEATURE_ID.TY_BOOL_AUTO_AWB, ref autoAWB);
            Console.WriteLine($"autoAWB = {autoAWB}");
            ret = cam.SetBool((int)EnDeviceComponent.TY_COMPONENT_RGB_CAM, (int)En_FEATURE_ID.TY_BOOL_AUTO_AWB, !autoAWB);
            ret = cam.GetBool((int)EnDeviceComponent.TY_COMPONENT_RGB_CAM, (int)En_FEATURE_ID.TY_BOOL_AUTO_AWB, ref autoAWB);
            Console.WriteLine($"autoAWB = {autoAWB}");
            ret = cam.SetBool((int)EnDeviceComponent.TY_COMPONENT_RGB_CAM, (int)En_FEATURE_ID.TY_BOOL_AUTO_AWB, !autoAWB);
            ret = cam.GetBool((int)EnDeviceComponent.TY_COMPONENT_RGB_CAM, (int)En_FEATURE_ID.TY_BOOL_AUTO_AWB, ref autoAWB);
            Console.WriteLine($"autoAWB = {autoAWB}");

            ret = cam.startCapture();
            var frame = cam.fetchFrame(2000, 2000);
            Console.WriteLine($"frame -1 errorcode = {frame.errorcode}");

            var depthStep = frame.depthImg.Step();
            var maskStep = frame.depthMaskImg.Step();
            Int64 depthSize = frame.depthImg.DataEnd().ToInt64() - frame.depthImg.Data().ToInt64();
            Int64 maskSize = frame.depthMaskImg.DataEnd().ToInt64() - frame.depthMaskImg.Data().ToInt64();
            Console.WriteLine($"frame -1 {frame.depthImg.Width} x {frame.depthImg.Height}");

            ret = cam.SetRegistration(ERegistrationMode.ERM_RGB_2_DEPTH);
            frame = cam.fetchFrame(2000, 2000);
            Console.WriteLine($"frame -2 errorcode = {frame.errorcode}");

            depthStep = frame.depthImg.Step();
            maskStep = frame.depthMaskImg.Step();
            depthSize = frame.depthImg.DataEnd().ToInt64() - frame.depthImg.Data().ToInt64();
            maskSize = frame.depthMaskImg.DataEnd().ToInt64() - frame.depthMaskImg.Data().ToInt64();
            Console.WriteLine($"frame -2 {frame.depthImg.Width} x {frame.depthImg.Height}");

            int ercode = cam.stopCapture();

            Console.WriteLine($"stop capture {ercode}");
            Console.ReadKey();
        }

        static void TestIREpipolarRectification(CameraSingle cam)
        {
            Console.WriteLine($" --- TestIREpipolarRectification --- ");
            int ret;

            //uint resolution = CameraSingle.ImageMode(TY_PIXEL_FORMAT_LIST.TY_PIXEL_FORMAT_DEPTH16, TY_RESOLUTION_MODE_LIST.TY_RESOLUTION_MODE_640x480);
            //ret = cam.SetEnum((int)EnDeviceComponent.TY_COMPONENT_DEPTH_CAM, (int)En_FEATURE_ID.TY_ENUM_IMAGE_MODE, resolution);

            BASALT_DEVICE_CONFIGURE_INFO info = new BASALT_DEVICE_CONFIGURE_INFO(true);
            ret = cam.configureComponent(ref info);
            Console.WriteLine($"configureComponent ret: {ret}");
            
            ret = cam.EnableIREpipolarRectification(true);
            Console.WriteLine($"EnableIREpipolarRectification ret: {ret}");

            int mode = (int)En_TRIGGER_MODE.TY_TRIGGER_MODE_VMD_CALI;
            int fps = 0;
            int duty = 0;
            int laser_stream = 0;
            int led_stream = 0;
            int led_expo = 1088;    // [3, 1649]
            int led_gain = 32;     // [0, 255]
            ret = cam.SetTriggerModeEx1(ref mode, ref fps, ref duty, ref laser_stream,ref led_stream, ref led_expo, ref led_gain);
            Console.WriteLine($"SetTriggerModeEx1 ret: {ret}");

            ret = cam.startCapture();
            Console.WriteLine($"start capture ret: {ret}");
            cam.sendSoftTrigger();

            Console.WriteLine($"fetchFrame 1 --- 1");
            var frame = cam.fetchFrame(2000, 2000);
            Console.WriteLine($"frame 1 errorcode: {frame.errorcode}");

            Console.WriteLine($"{frame.irLeftImg.Width} x {frame.irLeftImg.Height}");
            if (frame.irLeftImg != null)
            {
                using (Bitmap saveBitmap = (Bitmap)frame.irLeftImg.Clone())
                {
                    ColorPalette grayPalette = saveBitmap.Palette;
                    for (int i = 0; i < grayPalette.Entries.Length; i++)
                    {
                        grayPalette.Entries[i] = Color.FromArgb(i, i, i);
                    }
                    saveBitmap.Palette = grayPalette;
                    saveBitmap.Save(@"IR.png", ImageFormat.Png);
                }
            }

            CogImage16Range colImg16 = Create16Range(frame);
            CogImageFile cogImageFile = new CogImageFile();
            cogImageFile.Open("depth.idb", CogImageFileModeConstants.Write);
            cogImageFile.Append(colImg16);

            var depthStep = frame.depthImg.Step();
            var maskStep = frame.depthMaskImg.Step();
            Int64 depthSize = frame.depthImg.DataEnd().ToInt64() - frame.depthImg.Data().ToInt64();
            Int64 maskSize = frame.depthMaskImg.DataEnd().ToInt64() - frame.depthMaskImg.Data().ToInt64();

            ret = cam.stopCapture();
            Console.WriteLine($"{frame.depthImg.Width} x {frame.depthImg.Height}");
            Console.WriteLine($"stop capture 1 ret: {ret}");

            ret = cam.close();
            Console.WriteLine($"close ret: {ret}");
            Console.ReadKey();
        }

        static void Main(string[] args)
        {
            CameraSingle cameraSingle = new CameraSingle();
            VectorOfDeviceBaseInfo DeviceBaseInfoVecs = new VectorOfDeviceBaseInfo();
            //NativeMethods.refreshDevices(DeviceBaseInfoVecs.RawPtr);
            //BASALT_DEVICE_BASE_INFO[] ary = DeviceBaseInfoVecs.ToArray();
            //List<BASALT_DEVICE_BASE_INFO> deviceList = new List<BASALT_DEVICE_BASE_INFO>(ary);
            //string id = deviceList[0].id;
            int ret = cameraSingle.open("207000159015");
            //int ret = cameraSingle.open("207000132235");
            Console.WriteLine($"open {ret}");
            try
            {
                TestTrigger(cameraSingle);
                //TestRegistration(cameraSingle);
                //TestIREpipolarRectification(cameraSingle);
            }
            catch (Exception ex) { Console.WriteLine(ex.ToString()); }


            return;
        }
    }
}
