--  Copyright 2026 Intelligent Robotics Lab
--
--  Licensed under the Apache License, Version 2.0 (the "License");
--  you may not use this file except in compliance with the License.
--  You may obtain a copy of the License at
--
--      http://www.apache.org/licenses/LICENSE-2.0
--
--  Unless required by applicable law or agreed to in writing, software
--  distributed under the License is distributed on an "AS IS" BASIS,
--  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
--  See the License for the specific language governing permissions and
--  limitations under the License.


--  The server of the ROS 2 demos, in Ada: `ros2 run crom_examples add_two_ints_server_ada`.
--
--  Serves example_interfaces/srv/AddTwoInts on /add_two_ints. There is no callback: a hundred
--  times per second its step answers every request that arrived.

with Ada.Exceptions;
with Ada.Text_IO;
with Ada.Unchecked_Conversion;
with Interfaces;
with Crom;
with Crom.Services;
with Example_Interfaces.AddTwoInts_Request;
with Example_Interfaces.AddTwoInts_Response;

procedure Add_Two_Ints_Server is

   package Request renames Example_Interfaces.AddTwoInts_Request;
   package Response renames Example_Interfaces.AddTwoInts_Response;

   package Adders is new Crom.Services
     ("example_interfaces/srv/AddTwoInts",
      Request.Message, Request.Encode, Request.Decode,
      Response.Message, Response.Encode, Response.Decode);

   function To_Unsigned is new Ada.Unchecked_Conversion (Interfaces.Integer_64, Interfaces.Unsigned_64);
   function To_Signed is new Ada.Unchecked_Conversion (Interfaces.Unsigned_64, Interfaces.Integer_64);

   Component : Crom.Component;
   Service   : Adders.Server;

   function Add (R : Request.Message) return Response.Message is
      use type Interfaces.Unsigned_64;
   begin
      Crom.Log_Info
        (Component, "Incoming request a: " & Interfaces.Integer_64'Image (R.a) & " b: " & Interfaces.Integer_64'Image (R.b));
      --  The sum of two 64-bit numbers, wrapping as it does everywhere else.
      return (sum => To_Signed (To_Unsigned (R.a) + To_Unsigned (R.b)));
   end Add;

   procedure Answer is new Adders.Answer_All (Add);

   procedure Step (Cycle : in out Crom.Cycle) is
      pragma Unreferenced (Cycle);
   begin
      Answer (Service);
   end Step;

   procedure Run is new Crom.Run_Alone (Step);

   Report : Crom.Run_Report;

begin
   Crom.Init;
   Crom.Create (Component, "add_two_ints_server");
   Adders.Serve (Service, Component, "/add_two_ints");
   Crom.Log_Info (Component, "Ready to add two ints");
   Run (Component, Crom.Hz (100.0), Report);
exception
   when E : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "add_two_ints_server: " & Ada.Exceptions.Exception_Message (E));
      raise;
end Add_Two_Ints_Server;
