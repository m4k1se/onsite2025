import os
import pickle
from Crypto.Cipher import AES
from Crypto.Util.Padding import unpad
import hashlib

# 从密码生成密钥 (必须与加密脚本一致)
def derive_key(password):
    salt = b'fixed_salt_for_consistency'  # 必须与加密脚本一致
    key = hashlib.pbkdf2_hmac('sha256', password.encode(), salt, 100000)
    return key[:32]

# 解密文件
def decrypt_file(encrypted_path, password, output_path=None):
    key = derive_key(password)
    
    with open(encrypted_path, 'rb') as f:
        # 读取IV (前16字节)
        iv = f.read(AES.block_size)
        ciphertext = f.read()
    
    # 创建解密器
    cipher = AES.new(key, AES.MODE_CBC, iv)
    
    # 解密数据
    plaintext = unpad(cipher.decrypt(ciphertext), AES.block_size)
    
    if output_path:
        # 写入解密后的文件
        os.makedirs(os.path.dirname(output_path), exist_ok=True)
        with open(output_path, 'wb') as f_out:
            f_out.write(plaintext)
    
    return plaintext

# 内存中解密并返回内容
def decrypt_to_memory(relative_path, encrypted_folder, password):
    encrypted_path = os.path.join(encrypted_folder, relative_path + '.enc')
    if not os.path.exists(encrypted_path):
        raise FileNotFoundError(f"加密文件不存在: {encrypted_path}")
    
    return decrypt_file(encrypted_path, password=password)


# # 示例使用方式
# if __name__ == "__main__":
#     # 配置 - 必须与加密脚本中的密码一致
#     password1 = "85dd77fb-e9ccbc69-fecc7d49-41ce665e-18790fe9-03d91ab8-3eb85e89-01ebf95e"
#     encrypted_folder1 = "encrypted_data"  # 加密文件目录
#     try:
#         # 解密到内存
#         content = decrypt_to_memory("all_data_dict.pkl", "encrypted_data", password1)  # 返回的是二进制数据
#         data = pickle.loads(content)  # 反序列化为 Python 对象
#         print("解密后的对象:", data)  # 直接打印对象
        
#     except Exception as e:
#         print("解密失败:", str(e))