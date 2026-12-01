- rclcpp ros2 drone camera display node ( drone_visualizer.cpp ) ရေးရန်
- constructor အစတွင် ros2 စနစ်အတွင်းရှိ camera topic နှစ်ခုကို user က drop down list နှစ်ခုကနေ ရွေးပေးနိုင်အောင် ui ပြပေးရမည်။ 
- user မှာ ရွေးပေးလိုက်သော် image topic နှစ်ခု ဥပမာ ( ```/uav_1/camera/front/image``` , ```/uav_1/camera/back/image``` ) camera topic နှစ်ခုကို subscribe လုပ်ရမည်ဖြစ်သည်။
- ပြီးရင် image နှစ်ခုကို စုပေါင်းဖေါ်ပြမည့် ( ဥပမာ front image က size အကြီး, back image က size အသေး ) cv show window တစ်ခုဖြင့် ဖေါ်ပြရမည်။ 
    - အဲ့ဒီ front view နဲ့ back view တို့မှာ default  အားဖြင့် front view သည် active view ဖြစ်ပြီး image အကြီးနဲ့ပြထားမယ်။ back view သည် image အသေးနဲ့ပြထားရမည်။ back view ကို နှိပ်လိုက်ရင် back view သည် active view ဖြစ်ပြီး front view နဲ့ နေရာခြင်း swap ရပါမယ်။ နောက်တခါ front view ကို ပြန်နှိပ်ရင်လည်း front view active view ပြန်ဖြစ်ရပါမယ်။
    - အဲ့ဒီ windown ထဲက front view သို့မဟုတ် active view ထဲမှာ ```fpv_drone_osd_telemetry_categorization.md``` ထဲက စာသား အချက်အလက်များပါရမည်။
    - အဲ့ဒီ topic တွေကတော့ px4-autopilot ကနေတဆင့် micro xrce dds က လာမှာဖြစ်လို့ camera topic ရွေးပေးတဲ့ uav_1 namespace နဲ့ သက်ဆိုင်ရာ topic များကို subscribe လုပ်ထားရပါမယ်။ ပြီးရင် စာသားများကို front view သို့မဟုတ် active view ပေါ်မှာ ပြရပါမယ်။

- လိုအပ်ရင် lap မဖြစ်အောင်လို့ multi thread executor ကို သုံးပါ။

- USE_QUEST_VR ကို macro define ထားရင် နမူနာ function အလွတ်ရေးထားပြီး not define ထားမှ cv show window နဲ့ ပြရမှာဖြစ်ပါတယ်။
- user ကို ခဏ ပြပေးတဲ့ ui မှာလဲ default uncheck USE_QUEST_VR ပါရမည်။
